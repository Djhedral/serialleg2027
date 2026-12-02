/*
 * @file  task_receive.c
 * @brief 接收任务：所有"外部数据进来"的地方都在这里收口。
 *
 * 收哪几路：
 *   UART5  遥控器 DBUS（100000 bps、9 位数据、偶校验、2 停止位——别按普通串口配）
 *   USART1 裁判系统（115200，带 CRC，走 4 槽环形队列交给解析层）
 *   UART7 / USART10  SDM02 激光测距（上台阶/越障用；哨兵模式不用）
 *
 * 设计套路（很重要，新代码要照着写）：
 *   中断回调里**只做最少的事**：存数据、置事件组位、马上重新挂一次 DMA 接收；
 *   真正的解析/搬运放在任务里做。这样中断不会因为解析拖长而被别的中断打断。
 *
 * 事件组位定义在 task_general.h：RC / JUDGE / RC_ERROR / REFEREE_ERROR ...
 */
#include "task_receive.h"
#include "cmsis_os.h"
#include <string.h>

/* 两路测距的 DMA 接收缓冲：内容由 HAL 直接写进来，中断里只读不改 */
uint8_t uart7RecBuffer[DISTANCE_DMA_SIZE];
uint8_t uart10RecBuffer[DISTANCE_DMA_SIZE];
/* 下面一堆 volatile 计数/状态是给调试用的"体检数据"：收了多少帧、溢出多少次、
   最后一次收到多长、波特率切换成没成功。Watch 里看它们能快速判断"是线没接还是协议不对" */
volatile uint32_t distance_uart7_rx_event_cnt;
volatile uint32_t distance_uart7_rx_error_cnt;
volatile uint16_t distance_uart7_last_rx_size;
volatile uint8_t distance_uart7_last_rx_event;
volatile uint32_t distance_uart10_rx_event_cnt;
volatile uint32_t distance_uart10_rx_error_cnt;
volatile uint16_t distance_uart10_last_rx_size;
volatile uint8_t distance_uart10_last_rx_event;
volatile uint8_t distance_uart7_start_status = 0xFFU;
volatile uint8_t distance_uart10_start_status = 0xFFU;
volatile uint8_t distance_uart7_baud_status = 0xFFU;
volatile uint8_t distance_uart10_baud_status = 0xFFU;
volatile uint8_t distance_uart7_baud_switch_status = 0xFFU;
volatile uint8_t distance_uart10_baud_switch_status = 0xFFU;

/* SDM02 测距模块的上电流程参数：它默认 115200，要先发命令切成 460800 才能高速出数。
   下面三个延时分别对应：上电等模块启动、发完命令等它生效、单条命令的超时 */
#define SDM02_STARTUP_DELAY_MS 100U
#define SDM02_BAUD_SWITCH_DELAY_MS 20U
#define SDM02_COMMAND_TIMEOUT_MS 10U
#define SDM02_DEFAULT_BAUD 115200U
#define SDM02_TARGET_BAUD 460800U

/* 改串口波特率：H7 上必须先 Abort 再重新 Init，否则正在收的 DMA 会挡住配置。
   末尾关 FIFO 是因为 SDM02 的时序对 FIFO 延迟敏感（关掉后收得更及时）。 */
static HAL_StatusTypeDef distance_set_uart_baud(UART_HandleTypeDef *huart, uint32_t baudrate)
{
    HAL_StatusTypeDef status;

    (void)HAL_UART_Abort(huart);
    huart->Init.BaudRate = baudrate;
    status = HAL_UART_Init(huart);
    if (status == HAL_OK) {
        status = HAL_UARTEx_DisableFifoMode(huart);
    }
    return status;
}

/* 给 SDM02 发"以后请用 460800"的命令帧（5A 06 02 00 12 E5）。
   这是模块厂商规定的固定帧，末尾 E5 是校验，不要改。 */
static HAL_StatusTypeDef distance_set_sdm02_baud_460800(UART_HandleTypeDef *huart)
{
    static const uint8_t baud_command[] = {0x5AU, 0x06U, 0x02U, 0x00U, 0x12U, 0xE5U};

    return HAL_UART_Transmit(huart, (uint8_t *)baud_command, (uint16_t)sizeof(baud_command), SDM02_COMMAND_TIMEOUT_MS);
}

/* 发"开始连续测量"命令（5A 0A 02 02 00 F1），之后模块会自己按周期往外吐距离帧 */
static HAL_StatusTypeDef distance_start_sdm02(UART_HandleTypeDef *huart)
{
    static const uint8_t start_command[] = {0x5AU, 0x0AU, 0x02U, 0x02U, 0x00U, 0xF1U};

    return HAL_UART_Transmit(huart, (uint8_t *)start_command, (uint16_t)sizeof(start_command), SDM02_COMMAND_TIMEOUT_MS);
}

/* 把一个测距口配成 460800：先回到默认 115200 发命令，等 20 ms 让模块切过去，
   再把自己的串口也切到 460800。顺序不能反——先切自己的口就收不到模块的回应了。
   两个 status 输出参数只是为了把"成功与否"记下来方便调试。 */
static void distance_configure_sdm02_uart(UART_HandleTypeDef *huart,
                                          volatile uint8_t *baud_status,
                                          volatile uint8_t *baud_switch_status)
{
    (void)distance_set_uart_baud(huart, SDM02_DEFAULT_BAUD);
    *baud_status = (uint8_t)distance_set_sdm02_baud_460800(huart);
    osDelay(SDM02_BAUD_SWITCH_DELAY_MS);
    *baud_switch_status = (uint8_t)distance_set_uart_baud(huart, SDM02_TARGET_BAUD);
}

/* 重新挂一次"空闲中断 + DMA"接收。
   那句 CLEAR_BIT(...DMA_IT_HT) 是清掉"半传输中断"标志：
   如果不关，一帧数据收到一半就会触发一次 HT 中断，导致上层被半帧数据叫醒。 */
static void receive_distance_uart7(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, uart7RecBuffer, DISTANCE_DMA_SIZE) == HAL_OK) {
        CLEAR_BIT(((DMA_Stream_TypeDef *)(huart7.hdmarx)->Instance)->CR, DMA_IT_HT);
    }
}

/* 同上，另一路测距口（USART10） */
static void receive_distance_uart10(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart10, uart10RecBuffer, DISTANCE_DMA_SIZE) == HAL_OK) {
        CLEAR_BIT(((DMA_Stream_TypeDef *)(huart10.hdmarx)->Instance)->CR, DMA_IT_HT);
    }
}

/* 测距上电初始化：哨兵不用测距，直接返回（省下 100 ms 和两路串口）。
   步兵要跑完整流程：等模块启动 → 两路都切 460800 → 挂接收 → 发启动命令。
   顺序同样不能乱：先挂接收再发启动命令，否则第一批数据会丢。 */
void receive_distance(void)
{
    if (RobotProfile_IsSentry()) {
        return;
    }

    osDelay(SDM02_STARTUP_DELAY_MS);
    distance_configure_sdm02_uart(&huart7, &distance_uart7_baud_status, &distance_uart7_baud_switch_status);
    distance_configure_sdm02_uart(&huart10, &distance_uart10_baud_status, &distance_uart10_baud_switch_status);
    receive_distance_uart7();
    receive_distance_uart10();
    distance_uart7_start_status = (uint8_t)distance_start_sdm02(&huart7);
    distance_uart10_start_status = (uint8_t)distance_start_sdm02(&huart10);
}


uint8_t REFEREERecBuffer[REFEREE_DMA_SIZE];
void RefereeRec(void);

RefereeData_t RefereeData = {0};
RefereeData_t const *pRefereeData = &RefereeData;

#define REFEREE_RX_SLOT_COUNT (4U)
static uint8_t referee_rx_slots[REFEREE_RX_SLOT_COUNT][REFEREE_DMA_SIZE];
static uint16_t referee_rx_slot_size[REFEREE_RX_SLOT_COUNT];
static volatile uint8_t referee_rx_read_index = 0U;
static volatile uint8_t referee_rx_write_index = 0U;
static volatile uint8_t referee_rx_pending_count = 0U;

/* 从裁判环形队列取一帧：返回 1 表示取到了，0 表示队列空。
   为什么要队列：裁判帧是变长的，中断里只保存原始字节，解析慢一点就会覆盖下一帧。
   进/出临界区保护读写索引，因为写端在中断里。 */
static uint8_t RefereeRxPop(uint8_t *dest, uint16_t *size)
{
    uint8_t index;

    taskENTER_CRITICAL();
    if (referee_rx_pending_count == 0U) {
        taskEXIT_CRITICAL();
        return 0U;
    }

    index = referee_rx_read_index;
    *size = referee_rx_slot_size[index];
    memcpy(dest, referee_rx_slots[index], *size);
    referee_rx_read_index = (uint8_t)((referee_rx_read_index + 1U) % REFEREE_RX_SLOT_COUNT);
    referee_rx_pending_count--;
    taskEXIT_CRITICAL();

    return 1U;
}

/* 接收任务主体：先做一次性初始化（裁判接收、测距配置），然后死等事件组。
   每被叫醒一次，就按"哪些位被置了"分别处理：
     RC 位     → 解析遥控帧 + 叫醒决策任务（决策任务的"心跳"就是这来的）
     JUDGE 位  → 把环形队列里的裁判帧全部解析掉（可能是积压的多帧）
     带 ERROR 的位 → 重新初始化对应串口的接收（相当于软复位，保证能自愈）
   如果醒来发现一个位都没有（理论上不该发生），走 ERRORCUR 记录软件错误。 */
void task_receive(void *parameters)
{
    static EventBits_t currentEventGroupBits;

    (void)parameters;

    RefereeRec();
    receive_distance();

    while (1)
    {
        currentEventGroupBits = xEventGroupWaitBits(receiveEventGroup,
                                                    EVENT_GROUP_BITS,
                                                    pdTRUE,
                                                    pdFALSE,
                                                    portMAX_DELAY);

        (void)runtime_task_period_sample(&RuntimeMonitor.receive_task,
                                         &RuntimeMonitor.receive_task_probe,
                                         0.0f);

        if (currentEventGroupBits & EVENT_GROUP_BIT_RC) {
            rc_raw_data_update();
            rc_data_process();
            xTaskNotifyGive(TaskHandle_Decision);
        }

        if (currentEventGroupBits & EVENT_GROUP_BIT_JUDGE) {
            uint16_t referee_rx_size;

            while (RefereeRxPop(RefereeData.data, &referee_rx_size) != 0U) {
                RefereeData.size = referee_rx_size;
                RefereeReceive(RefereeData.size, RefereeData.data);
            }
        }

        if (currentEventGroupBits & EVENT_GROUP_BIT_RC_ERROR) {
            rc_start_rec();
        }

        if (currentEventGroupBits & EVENT_GROUP_BIT_REFEREE_ERROR) {
            RefereeRec();
        }

        if (currentEventGroupBits == 0U) {
            ERRORCUR();
        }
    }
}

/* 串口空闲中断回调：四路串口共用一个回调，靠 huart 指针区分。
 * 中断里只做三件事：拷数据 / 置事件位 / 立刻重挂接收。解析全部留给任务。
 * 注意裁判那一路还多了个"队列满了就丢帧并计数"的保护，防止高速刷帧把队列撑爆。
 * 末尾的 portYIELD_FROM_ISR 是 FreeRTOS 要求的：如果被唤醒的任务优先级更高，
 * 就在这里立刻切过去，而不是等中断返回后靠调度器。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &REFEREE_HUART)
    {
        if ((Size > 0U) && (Size <= REFEREE_DMA_SIZE)) {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            uint8_t index = referee_rx_write_index;

            if (referee_rx_pending_count < REFEREE_RX_SLOT_COUNT) {
                memcpy(referee_rx_slots[index], REFEREERecBuffer, Size);
                referee_rx_slot_size[index] = Size;
                referee_rx_write_index = (uint8_t)((referee_rx_write_index + 1U) % REFEREE_RX_SLOT_COUNT);
                referee_rx_pending_count++;

                refereeParseMonitor.rx_event_count++;
                refereeParseMonitor.last_rx_size = Size;
                refereeParseMonitor.last_rx_event = (uint8_t)huart->RxEventType;

                xEventGroupSetBitsFromISR(receiveEventGroup, EVENT_GROUP_BIT_JUDGE, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            } else {
                refereeParseMonitor.rx_queue_overflow_count++;
            }
        } else {
            refereeParseMonitor.rx_drop_count++;
        }

        RefereeRec();
    }
    else if (huart == &RC_UART)
    {
        if (Size == RC_FRAME_LEN) {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            xEventGroupSetBitsFromISR(receiveEventGroup, EVENT_GROUP_BIT_RC, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        } else {
            __NOP();
        }

        rc_start_rec();
    }
    else if (!RobotProfile_IsSentry() && huart == &huart7)
    {
        if ((Size > 0U) && (Size <= DISTANCE_DMA_SIZE)) {
            distance_uart7_rx_event_cnt++;
            distance_uart7_last_rx_size = Size;
            distance_uart7_last_rx_event = (uint8_t)huart->RxEventType;
            distance_datacheck(uart7RecBuffer, Size);
        }
        receive_distance_uart7();
    }
    else if (!RobotProfile_IsSentry() && huart == &huart10)
    {
        if ((Size > 0U) && (Size <= DISTANCE_DMA_SIZE)) {
            distance_uart10_rx_event_cnt++;
            distance_uart10_last_rx_size = Size;
            distance_uart10_last_rx_event = (uint8_t)huart->RxEventType;
            distance_uart10_datacheck(uart10RecBuffer, Size);
        }
        receive_distance_uart10();
    }
}

/* 串口错误回调（溢出、噪声、帧错误等）：不在这里做恢复动作，
   只置"该路出错"的事件位并（测距那两路）立即重挂接收，
   真正的重新初始化由任务上下文执行——中断里调 HAL_UART_Init 太重且有风险。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &RC_UART)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xEventGroupSetBitsFromISR(receiveEventGroup, EVENT_GROUP_BIT_RC_ERROR, &xHigherPriorityTaskWoken);
    }

    if (huart == &REFEREE_HUART) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xEventGroupSetBitsFromISR(receiveEventGroup, EVENT_GROUP_BIT_REFEREE_ERROR, &xHigherPriorityTaskWoken);
    }

    if (!RobotProfile_IsSentry() && huart == &huart7) {
        distance_uart7_rx_error_cnt++;
        receive_distance_uart7();
    }

    if (!RobotProfile_IsSentry() && huart == &huart10) {
        distance_uart10_rx_error_cnt++;
        receive_distance_uart10();
    }

}
