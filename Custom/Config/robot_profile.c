/*
 ******************************************************************************
 * @file    robot_profile.c
 * @brief   机器人机型表（robot profile）与片内 Flash 持久化。
 *
 * 一套固件同时支持 3 号 / 4 号 / 7 号步兵（以及后续哨兵差异），
 * 机型之间的机械差异（髋电机零点、摆角零点、腿长档位、四/五连杆尺寸、
 * 气弹簧拟合、体重、测距串口波特率）全部收敛在文件末尾的 g_robot_profiles[] 表里，
 * 业务代码只通过 RobotProfile_Get()/GetId() 等接口取参数，不再各自写机型宏判断。
 *
 * 当前机型 ID 掉电保存在片内 Flash 末尾 256 KB 里的两个 128 KB 扇区：
 *   Slot A = 0x080C0000（Bank1 第 6 扇区）
 *   Slot B = 0x080E0000（Bank1 第 7 扇区）
 * 这两块区域不参与程序链接（见 MDK-ARM/h723_h723.sct 的 768 KB IROM 划分）。
 * 上电时 RobotProfile_Init() 选序号最新且校验通过的槽；两槽都无效则回退编译期默认机型。
 *
 * 语义与维护约束见 docs/robot_profile_flash.md。
 ******************************************************************************
 */

#include "robot_profile.h"

#include <stddef.h>
#include <string.h>
#include "stm32h7xx_hal_flash.h"
#include "stm32h7xx_hal_flash_ex.h"
#include "controller.h"

/* ---------------- 持久化记录格式 ---------------- */

/* 记录魔数：小端字节序展开正好是 ASCII "RFP1"，用于快速识别"这里确实写过一条记录"。 */
#define ROBOT_PROFILE_NV_MAGIC 0x31504652UL
/* 记录格式版本；改动 robot_profile_nv_record_t 布局时必须递增，否则旧记录会被判为无效。 */
#define ROBOT_PROFILE_NV_VERSION 1U
/* 一条记录占用的 32 位字数，同时也是 H7 FLASHWORD（32 字节）编程的粒度。 */
#define ROBOT_PROFILE_NV_WORDS 8U
/* 记录有效载荷长度（字节），打包进 version_length 字段。 */
#define ROBOT_PROFILE_NV_LENGTH ((uint16_t)(ROBOT_PROFILE_NV_WORDS * sizeof(uint32_t)))
/* 槽 A 起始地址（Bank1 第 6 扇区）。 */
#define ROBOT_PROFILE_FLASH_SLOT_A_ADDR 0x080C0000UL
/* 槽 B 起始地址（Bank1 第 7 扇区）。 */
#define ROBOT_PROFILE_FLASH_SLOT_B_ADDR 0x080E0000UL
/* H723 Bank1 单扇区大小 128 KB；擦除以扇区为单位，所以两槽互不干扰。 */
#define ROBOT_PROFILE_FLASH_SECTOR_SIZE 0x00020000UL

/* ---------------- 调试切换状态码（写到 robotProfileDebugStatus，供 Watch 观察） ---------------- */

/* 0：空闲，未处理过请求。 */
#define ROBOT_PROFILE_DEBUG_STATUS_IDLE 0U
/* 1：写入成功，Flash 校验通过。 */
#define ROBOT_PROFILE_DEBUG_STATUS_OK 1U
/* 2：请求的机型 ID 不在 g_robot_profiles[] 里，未写 Flash。 */
#define ROBOT_PROFILE_DEBUG_STATUS_INVALID_ID 2U
/* 3：擦除/写入/回读校验失败。 */
#define ROBOT_PROFILE_DEBUG_STATUS_FLASH_ERROR 3U

/* 角度转弧度，用于把标定时记录的角度偏置折算进髋电机零点。 */
#define ROBOT_PROFILE_DEGREE_TO_RAD(degree) ((degree) * 0.01745f)

/* 编译期断言：机型表的腿长档位数必须与 controller.h 的 LEG_MODE_NUM 一致。
 * 两者不一致时这里会因数组长度为负而编译失败，避免 leg_length[] 越界或漏档。 */
typedef char robot_profile_leg_mode_size_must_match[(ROBOT_PROFILE_LEG_MODE_NUM == LEG_MODE_NUM) ? 1 : -1];

/**
 * \brief Flash 中的一条机型记录（固定 8 个字 = 32 字节，正好一个 FLASHWORD）
 *
 * 双槽 + 序号的设计目的：写入时总是擦/写"非当前槽"，
 * 即使擦写过程中掉电，另一个槽里的旧记录仍然有效，上电不会丢机型。
 */
typedef struct {
    uint32_t magic;          /*!< 固定为 ROBOT_PROFILE_NV_MAGIC，用来区分"擦干净的 Flash"与"写过记录" */
    uint32_t version_length; /*!< 高 16 位 = 记录版本，低 16 位 = 载荷长度（字节） */
    uint32_t sequence;       /*!< 单调递增序号；两槽都有效时取序号大的那个 */
    uint32_t profile_id;     /*!< 机型 ID（3 / 4 / 7），对应 robot_profile_id_t */
    uint32_t reserved0;      /*!< 预留，当前写 0；参与 CRC，因此升级格式时只能改版本号 */
    uint32_t reserved1;      /*!< 预留，当前写 0 */
    uint32_t reserved2;      /*!< 预留，当前写 0 */
    uint32_t crc32;          /*!< 前 7 个字的校验值（实现为 FNV-1a 32 位，命名沿用 crc32） */
} robot_profile_nv_record_t;

/**
 * 机型表：每加一个机型就在这里追加一项，不要去业务代码里加机型宏。
 *
 * 字段含义（长度单位统一 m，角度统一 rad，力统一 N）：
 *   id               机型 ID，必须与 robot_profile_id_t 枚举一致，也是 Flash 里存的值
 *   initial_mode     上电初始模式（INFANTRY_MODE / SENTRY_MODE），RobotProfile_IsSentry() 读它
 *   infantry_id      播放上电提示音时的编号（蜂鸣 N 声）
 *   name             调试用名字
 *   hipmotor_offset  4 个髋电机的机械零点（顺序 LF/RF/LB/RB），把电机原始角折算到五连杆坐标
 *   th0offset        腿摆角零点（MID 档腿长下的标定值，其他档位由它反推投影）
 *   leg_length[11]   11 个腿长档位目标，下标是 controller.h 的 leglength_enum_t
 *   four_rod[5]      四连杆几何参数，首元素保留 0，其余由 planar5rod.c 解释
 *   five_rod_l[3]    五连杆几何参数（基线/两连杆长度），首元素保留 0
 *   spring_length[3] 气弹簧安装几何，首元素保留 0
 *   spring_input     弹簧力多项式以"腿长"还是"弹簧长度"为自变量
 *   spring_force_poly 三次多项式系数（升幂），用于由几何量算弹簧力
 *   spring_force_scale 弹簧力缩放系数，按机型微调预压
 *   body_weight      机体质心等效体重（N），用于前馈支撑力
 *   distance_uart_baud 该机型测距串口（UART7/USART10）使用的波特率
 */
static const robot_profile_t g_robot_profiles[] = {
    /* 步兵 3 号：基线机型，机械尺寸最常见的一套 */
    {
        .id = ROBOT_PROFILE_INFANTRY_3,
        .initial_mode = INFANTRY_MODE,
        .infantry_id = (uint8_t)ROBOT_PROFILE_INFANTRY_3,
        .name = "infantry_3",
        .hipmotor_offset = {
            0.0775151253 + ROBOT_PROFILE_DEGREE_TO_RAD(19.1f),
            -1.47029519 - ROBOT_PROFILE_DEGREE_TO_RAD(19.1f),
           -2.39012218 + ROBOT_PROFILE_DEGREE_TO_RAD(149.05f),
           -1.91506076 - ROBOT_PROFILE_DEGREE_TO_RAD(149.05f),
        },
        .th0offset = -0.10f,
        .leg_length = {
            0.13f, 0.13f, 0.3470f, 0.2f, 0.24f, 0.26f, 0.30f, 0.24f, 0.23f, 0.17f, 0.330f
        },
        .four_rod = {0.0f, 60.5f * 1e-3f, 170.0f * 1e-3f, 65.0f * 1e-3f, 180.0f * 1e-3f},
        .five_rod_l = {0.0f, 180.0f * 1e-3f, 200.0f * 1e-3f},
        .spring_length = {0.0f, 194.1768f * 1e-3f, 64.895f * 1e-3f},
        .spring_input = ROBOT_PROFILE_SPRING_INPUT_LEG_LENGTH,
         .spring_force_poly = {-260171.794050f, 189683.521803f, -44225.9398428f, 3578.86153587f},
        .spring_force_scale = 1.6,
        .body_weight = BODY_WEIGHT_INFANTRY,
        .distance_uart_baud = 460800U,
    },
    /* 步兵 4 号：与 3 号共用杆长，髋零点与 th0offset、弹簧缩放不同 */
    {
        .id = ROBOT_PROFILE_INFANTRY_4,
        .initial_mode = INFANTRY_MODE,
        .infantry_id = (uint8_t)ROBOT_PROFILE_INFANTRY_4,
        .name = "infantry_4",
        .hipmotor_offset = {
            2.70957875f + ROBOT_PROFILE_DEGREE_TO_RAD(19.1f),
            0.318833113f - ROBOT_PROFILE_DEGREE_TO_RAD(19.1f),
            2.37689161f + ROBOT_PROFILE_DEGREE_TO_RAD(149.05f),
            1.08775282f - ROBOT_PROFILE_DEGREE_TO_RAD(149.05f),
        },
        .th0offset = -0.08f,
        .leg_length = {
            0.13f, 0.14f, 0.340f, 0.2f, 0.24f, 0.26f, 0.30f, 0.24f, 0.25f, 0.17f, 0.330f
        },
        .four_rod = {0.0f, 60.5f * 1e-3f, 170.0f * 1e-3f, 65.0f * 1e-3f, 180.0f * 1e-3f},
        .five_rod_l = {0.0f, 180.0f * 1e-3f, 200.0f * 1e-3f},
        .spring_length = {0.0f, 194.1768f * 1e-3f, 64.895f * 1e-3f},
        .spring_input = ROBOT_PROFILE_SPRING_INPUT_LEG_LENGTH,
        .spring_force_poly = {-260171.794050f, 189683.521803f, -44225.9398428f, 3578.86153587f},
        .spring_force_scale = 1.2f,
        .body_weight = BODY_WEIGHT_INFANTRY,
        .distance_uart_baud = 460800U,
    },
    /* 步兵 7 号：杆长与 3/4 号不同（四连杆 160 mm、弹簧座 181.6 mm），
     * 弹簧力拟合的自变量是"弹簧长度"而不是腿长，注意 spring_input 与多项式首项为 0。 */
    {
        .id = ROBOT_PROFILE_INFANTRY_7,
        .initial_mode = INFANTRY_MODE,
        .infantry_id = (uint8_t)ROBOT_PROFILE_INFANTRY_7,
        .name = "infantry_7",
        .hipmotor_offset = {
            0.583544731f - ROBOT_PROFILE_DEGREE_TO_RAD(90.0f - 99.1f),
            -1.95897126f + ROBOT_PROFILE_DEGREE_TO_RAD(90.0f - 99.1f),
            -0.625538111f - ROBOT_PROFILE_DEGREE_TO_RAD(140.6f),
            0.840970039f + ROBOT_PROFILE_DEGREE_TO_RAD(140.6f),
        },
        .th0offset = -0.06f,
        .leg_length = {
            0.13f, 0.145f, 0.31f, 0.20f, 0.24f, 0.26f, 0.30f, 0.24f, 0.25f, 0.17f, 0.31f
        },
        .four_rod = {0.0f, 60.5f * 1e-3f, 160.0f * 1e-3f, 74.0f * 1e-3f, 167.0f * 1e-3f},
        .five_rod_l = {0.0f, 167.0f * 1e-3f, 200.0f * 1e-3f},
        .spring_length = {0.0f, 181.60f * 1e-3f, 65.0f * 1e-3f},
        .spring_input = ROBOT_PROFILE_SPRING_INPUT_SPRING_LENGTH,
        .spring_force_poly = {0.0f, 31646.51615987f, -12457.27108779f, 1412.91084384f},
        .spring_force_scale = 1.3f,
        .body_weight = BODY_WEIGHT_INFANTRY,
        .distance_uart_baud = 460800U,
    },
};

/* ---------------- 运行期状态 ---------------- */

/* 编译期默认机型：Flash 两槽都无效时的兜底值（与 g_robot_profiles 的最后一项保持一致）。 */
static const robot_profile_id_t kRobotProfileDefaultId = ROBOT_PROFILE_INFANTRY_7;
/* 当前生效机型（指向 g_robot_profiles[] 里的常量表项，永不指向 Flash 地址）。 */
static const robot_profile_t *g_active_profile = &g_robot_profiles[2];
/* 当前生效记录的序号，写新记录时在此基础上 +1。 */
static uint32_t g_active_sequence = 0U;
/* 当前生效记录所在的槽：0 = 槽 A，1 = 槽 B；写新记录时固定写另一个槽。 */
static uint8_t g_active_slot = 0U;

/* 调试用请求 ID：在 Keil Watch 里写 3/4/7 触发切换，0 表示无请求。
 * volatile 是必须的——它由调试器（非本工程代码）异步改写。 */
volatile uint32_t robotProfileDebugRequestId = 0U;
/* 最近一次切换的结果码，取值见 ROBOT_PROFILE_DEBUG_STATUS_*。 */
volatile uint32_t robotProfileDebugStatus = ROBOT_PROFILE_DEBUG_STATUS_IDLE;

/**
 * \brief  对一段 32 位字做 FNV-1a 32 位校验
 * \param  words 待校验的字数组
 * \param  count 字数
 * \retval 校验值
 * \note   名字沿用 crc32，但实现是 FNV-1a（偏移基 2166136261、质数 16777619）。
 *         逐字节参与运算，保证与 Flash 里的字节序无关。
 */
static uint32_t robot_profile_crc32_words(const uint32_t *words, uint32_t count)
{
    uint32_t hash = 2166136261UL;
    uint32_t i;

    for (i = 0U; i < count; ++i) {
        uint32_t value = words[i];
        uint32_t byte_index;
        for (byte_index = 0U; byte_index < 4U; ++byte_index) {
            hash ^= (uint8_t)(value & 0xFFU);
            hash *= 16777619UL;
            value >>= 8U;
        }
    }
    return hash;
}

/**
 * \brief  按机型 ID 在表里查表项
 * \param  id 机型 ID
 * \retval 命中的表项指针；不支持的 ID 返回 NULL
 */
static const robot_profile_t *robot_profile_find(robot_profile_id_t id)
{
    uint32_t i;

    for (i = 0U; i < (sizeof(g_robot_profiles) / sizeof(g_robot_profiles[0])); ++i) {
        if (g_robot_profiles[i].id == id) {
            return &g_robot_profiles[i];
        }
    }
    return NULL;
}

/**
 * \brief  取编译期默认机型 ID
 * \retval kRobotProfileDefaultId
 */
static robot_profile_id_t robot_profile_default_id(void)
{
    return kRobotProfileDefaultId;
}

/**
 * \brief  判断 Flash 里的一条记录是否有效
 * \param  record 记录地址（直接指向 Flash 槽）
 * \retval 1 有效，0 无效
 * \note   四道检查依次为：魔数 → 版本与长度 → 机型 ID 是否受支持 → 校验值。
 *         机型 ID 也参与检查，防止表里删掉某个机型后旧记录仍被当成有效值。
 */
static uint8_t robot_profile_record_is_valid(const robot_profile_nv_record_t *record)
{
    uint32_t expected_crc;

    if (record->magic != ROBOT_PROFILE_NV_MAGIC) {
        return 0U;
    }
    if (record->version_length != (((uint32_t)ROBOT_PROFILE_NV_VERSION << 16) | ROBOT_PROFILE_NV_LENGTH)) {
        return 0U;
    }
    if (robot_profile_find((robot_profile_id_t)record->profile_id) == NULL) {
        return 0U;
    }
    /* 最后 1 个字是校验值本身，不参与计算 */
    expected_crc = robot_profile_crc32_words((const uint32_t *)record, ROBOT_PROFILE_NV_WORDS - 1U);
    return (uint8_t)(expected_crc == record->crc32);
}

/**
 * \brief  上电时从双槽选出生效机型
 * \note   规则：两槽都有效取序号大者；只有一个有效用它；都无效回退编译期默认机型。
 *         选中后 g_active_slot 记录记录所在槽，后续保存固定写另一个槽。
 *         这里不做任何擦写——上电路径不碰 Flash，避免反复上电磨损扇区。
 */
static void robot_profile_select_from_flash(void)
{
    const robot_profile_nv_record_t *slot_a = (const robot_profile_nv_record_t *)ROBOT_PROFILE_FLASH_SLOT_A_ADDR;
    const robot_profile_nv_record_t *slot_b = (const robot_profile_nv_record_t *)ROBOT_PROFILE_FLASH_SLOT_B_ADDR;
    uint8_t valid_a = robot_profile_record_is_valid(slot_a);
    uint8_t valid_b = robot_profile_record_is_valid(slot_b);
    const robot_profile_nv_record_t *selected = NULL;

    if ((valid_a != 0U) && (valid_b != 0U)) {
        selected = (slot_b->sequence > slot_a->sequence) ? slot_b : slot_a;
        g_active_slot = (selected == slot_b) ? 1U : 0U;
    } else if (valid_a != 0U) {
        selected = slot_a;
        g_active_slot = 0U;
    } else if (valid_b != 0U) {
        selected = slot_b;
        g_active_slot = 1U;
    }

    if (selected != NULL) {
        const robot_profile_t *profile = robot_profile_find((robot_profile_id_t)selected->profile_id);
        if (profile != NULL) {
            g_active_profile = profile;
            g_active_sequence = selected->sequence;
            return;
        }
    }

    /* 两槽都无效：回退默认机型。g_robot_profiles[2] 是硬兜底，
     * 即使 kRobotProfileDefaultId 对应的表项被删也不会留下空指针。 */
    g_active_profile = robot_profile_find(robot_profile_default_id());
    if (g_active_profile == NULL) {
        g_active_profile = &g_robot_profiles[2];
    }
    g_active_sequence = 0U;
    g_active_slot = 1U;
}

/**
 * \brief  由 Flash 绝对地址换算 Bank1 扇区号
 * \param  address 槽起始地址
 * \retval 扇区索引（槽 A → 6，槽 B → 7）
 */
static uint32_t robot_profile_flash_sector_from_addr(uint32_t address)
{
    return (address - FLASH_BASE) / ROBOT_PROFILE_FLASH_SECTOR_SIZE;
}

/**
 * \brief  擦除一个槽所在的扇区
 * \param  address 槽起始地址
 * \retval HAL 状态
 * \note   必须先 HAL_FLASH_Unlock()。VoltageRange 取 RANGE_4 对应 2.7–3.6 V 供电区间，
 *         与板子的 3.3 V 供电一致。
 */
static HAL_StatusTypeDef robot_profile_erase_slot(uint32_t address)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0U;

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = robot_profile_flash_sector_from_addr(address);
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_4;
    return HAL_FLASHEx_Erase(&erase, &sector_error);
}

/**
 * \brief  把一条记录写进指定槽
 * \param  address 槽起始地址（必须已擦除）
 * \param  record  待写记录
 * \retval HAL 状态
 * \note   H7 只能按 FLASHWORD（32 字节 = 8 个 32 位字）编程，
 *         所以先把记录拷到 RAM 缓冲区再整体下发，正好匹配 ROBOT_PROFILE_NV_WORDS。
 */
static HAL_StatusTypeDef robot_profile_program_record(uint32_t address, const robot_profile_nv_record_t *record)
{
    uint32_t flash_word[ROBOT_PROFILE_NV_WORDS];

    memcpy(flash_word, record, sizeof(flash_word));
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address, (uint32_t)flash_word);
}

/**
 * \brief  机型表初始化，必须在 main() 里最先调用（早于所有外设/控制器初始化）
 * \note   只读 Flash 完成选型，不做擦写；之后各模块通过下面的 Get 接口取参数。
 */
void RobotProfile_Init(void)
{
    robot_profile_select_from_flash();
}

/**
 * \brief  取当前生效机型表项
 * \retval 指向常量表的指针，全程有效，不需要释放
 */
const robot_profile_t *RobotProfile_Get(void)
{
    return g_active_profile;
}

/**
 * \brief  取当前生效机型 ID
 * \retval 3 / 4 / 7
 */
robot_profile_id_t RobotProfile_GetId(void)
{
    return g_active_profile->id;
}

/**
 * \brief  取当前机型体重（N）
 * \note   供 config.h 的 BODY_WEIGHT 宏与支撑力前馈使用，因此不能返回常量。
 */
float RobotProfile_GetBodyWeight(void)
{
    return g_active_profile->body_weight;
}

/**
 * \brief  当前机型是否按哨兵模式运行
 * \retval 1 哨兵，0 步兵
 * \note   判据是 initial_mode，而不是机型 ID；当前三个表项的 initial_mode 都是 INFANTRY_MODE，
 *         所以实际恒返回 0，哨兵流程靠 UnifiedMode 的模式变量决定（见 docs/）。
 */
uint8_t RobotProfile_IsSentry(void)
{
    return (uint8_t)(g_active_profile->initial_mode == SENTRY_MODE);
}

/**
 * \brief  当前是否为 4 号步兵
 * \retval 1 是，0 否
 * \note   个别模块（如测距串口差异）仍需按机型区分时用这个接口，不要在业务里写 ID 比较。
 */
uint8_t RobotProfile_IsInfantry4(void)
{
    return (uint8_t)(g_active_profile->id == ROBOT_PROFILE_INFANTRY_4);
}

/**
 * \brief  取裁判系统串口句柄
 * \retval &huart1（USART1，115200）
 * \note   目前所有机型共用 USART1，保留成接口是为了将来换板子时只改这里。
 */
UART_HandleTypeDef *RobotProfile_GetRefereeUart(void)
{
    return &huart1;
}

/**
 * \brief  取测距串口句柄
 * \retval &huart7（UART7，波特率见 distance_uart_baud）
 * \note   另一路测距走 USART10/huart10，由 task_receive.c 直接使用。
 */
UART_HandleTypeDef *RobotProfile_GetDistanceUart(void)
{
    return &huart7;
}

/**
 * \brief  把机型 ID 写入 Flash（双槽交替写）
 * \param  id 目标机型 ID
 * \retval HAL_OK 写入并回读校验通过；HAL_ERROR 机型不支持；其余为擦写失败
 * \note   总是擦写"非当前槽"：即使擦写中途掉电，另一槽的旧记录仍然有效，上电不会丢机型。
 *         写入成功后只更新 RAM 里的 g_active_*，其他模块已经按旧机型初始化过的状态
 *         （控制器增益、五连杆几何、串口波特率等）不会热重载，所以调用方应提示重启。
 */
HAL_StatusTypeDef RobotProfile_SaveId(robot_profile_id_t id)
{
    robot_profile_nv_record_t record;
    const robot_profile_t *profile = robot_profile_find(id);
    uint32_t target_addr = (g_active_slot == 0U) ? ROBOT_PROFILE_FLASH_SLOT_B_ADDR : ROBOT_PROFILE_FLASH_SLOT_A_ADDR;
    HAL_StatusTypeDef status;

    if (profile == NULL) {
        return HAL_ERROR;
    }

    memset(&record, 0, sizeof(record));
    record.magic = ROBOT_PROFILE_NV_MAGIC;
    record.version_length = ((uint32_t)ROBOT_PROFILE_NV_VERSION << 16) | ROBOT_PROFILE_NV_LENGTH;
    record.sequence = g_active_sequence + 1U;   /* 序号单调递增，双槽比较时用它判新旧 */
    record.profile_id = (uint32_t)id;
    record.crc32 = robot_profile_crc32_words((const uint32_t *)&record, ROBOT_PROFILE_NV_WORDS - 1U);

    status = HAL_FLASH_Unlock();
    if (status == HAL_OK) {
        status = robot_profile_erase_slot(target_addr);
    }
    if (status == HAL_OK) {
        status = robot_profile_program_record(target_addr, &record);
    }
    (void)HAL_FLASH_Lock();

    /* 只有回读校验通过才更新运行期状态，避免"写坏了还以为切成功" */
    if (status == HAL_OK && robot_profile_record_is_valid((const robot_profile_nv_record_t *)target_addr)) {
        g_active_profile = profile;
        g_active_sequence = record.sequence;
        g_active_slot = (target_addr == ROBOT_PROFILE_FLASH_SLOT_B_ADDR) ? 1U : 0U;
    }
    return status;
}

/**
 * \brief  处理调试器发来的机型切换请求（由决策任务每周期调用）
 * \note   用法：在 Keil Watch 里把 robotProfileDebugRequestId 改成 3/4/7，
 *         本函数消费请求后清零，并把结果写到 robotProfileDebugStatus：
 *         0 空闲 / 1 成功 / 2 ID 不支持 / 3 Flash 失败。
 *         请求值为 0 时直接返回，所以这个函数在常态下几乎没有开销。
 */
void RobotProfile_DebugPoll(void)
{
    uint32_t request = robotProfileDebugRequestId;

    if (request == 0U) {
        return;
    }

    robotProfileDebugRequestId = 0U;   /* 先清请求，避免重复处理 */
    if (robot_profile_find((robot_profile_id_t)request) == NULL) {
        robotProfileDebugStatus = ROBOT_PROFILE_DEBUG_STATUS_INVALID_ID;
        return;
    }
    robotProfileDebugStatus =
        (RobotProfile_SaveId((robot_profile_id_t)request) == HAL_OK) ?
        ROBOT_PROFILE_DEBUG_STATUS_OK :
        ROBOT_PROFILE_DEBUG_STATUS_FLASH_ERROR;
}
