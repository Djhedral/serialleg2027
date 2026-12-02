#include "task_general.h"
#include "decision.h"
#include "stdio.h"
#include "bsp_dwt.h"
extern Ordinary_Least_Squares_t OLS_Detector[LQR_NUM_STATE];
void JudgeDataDefault(void);
void RefereeRec(void);
uint32_t JudgeData();
#define REFEREE_DATA_TIMEOUT_MS 150U
TimerHandle_t WarnTimer;
TimerHandle_t DownStand;
uint32_t ID_DownStand = 1;
uint8_t error_char[20][100]={"0","1","2","3","4","5","6","7","8","9","10","11","12","13","14","15"};
runtime_monitor_t RuntimeMonitor = {
    {CONTROL_TASK_PERIOD_S * 1000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {ESTIMATE_TASK_PERIOD_S * 1000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {14.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {6.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {IMU_SAMPLE_PERIOD_S * 1000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {6.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
    {20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0U, 0U},
};
static void WarnTimerCallback(xTimerHandle pxTimer){
		void (*Bzfun)(void)= pvTimerGetTimerID(pxTimer);
		if(Bzfun){
           // Buzzer(Bzfun, false);
        }
}
void TimerInit(){
    WarnTimer = xTimerCreate("GG!", 1000, pdTRUE, &Buzzer_Warning, WarnTimerCallback);
    //DownStand = xTimerCreate("StandDown", 300, pdTRUE, &ID_DownStand, vTimerCallback);
}
void CapCheck(void){
    static TickType_t last_cap_buzz = 0;
    TickType_t NowTime = xTaskGetTickCount();
    if(ext_game_robot_status.power_management_chassis_output == 1){
        if(NowTime - pSuperCap->timestamp > 100U){
            if((SAFE_CAP_OFFLINE_BUZZER_ENABLE != 0U) && ((NowTime - last_cap_buzz) > 2000U)){
                Buzzer(CapOffline, false);
                last_cap_buzz = NowTime;
            }
        }
    }
}
void ShootCheck(void){
	if(ext_shoot_data.initial_speed > 29.9f){
       // Buzzer(Buzzer_OverShot, false);
    }
}
void DivergenceDetect(){
	static uint32_t DwtTime;
    static int32_t GGCnt = 0 ,isDown =0;
	if(pClass->ctrl_mode == CTRL_FALL){
		isDown =0;
        GGCnt = 1;
		return;
	}

    if(fabs(new_modle.u[0]) > MAXTORQUE || fabs(new_modle.u[1]) > MAXTORQUE){
        GGCnt ++;
    }
    else{
        GGCnt --;
    }
    GGCnt = Limiter_HOL(GGCnt, 40, 0);
		new_modle.u[0] = Limiter(new_modle.u[0], MAXTORQUE);
    new_modle.u[1] = Limiter(new_modle.u[1], MAXTORQUE);
    if(pClass->ctrl_mode != CTRL_FALL2NORMAL &&GGCnt > 20 && isDown == 0 && system_d.leg_length_d[system_d.leg_length_mode]>0.30&&!pClass->pitch_back && system_d.leg_length_mode != STAGE2){
        //SetLegLength(SAFE);
				isDown = 1;
        //QACTIVE_POST(AO_Class1, Q_NEW(QEvt, DOWN_SIG), NULL);
    }
    if(GGCnt == 0 &&isDown == 1){
		isDown =0;
        //SetLegLength(MID);
        //QACTIVE_POST(AO_Class1, Q_NEW(QEvt, NORMAL_SIG), NULL);
    }

	
}

void MonitorTask(void *parameter)
{
    int16_t A = 0;
    uint32_t cnt;
    vTaskDelay(300);
    while(1)
    {
        (void)runtime_task_period_sample(&RuntimeMonitor.monitor_task,
                                         &RuntimeMonitor.monitor_task_probe,
                                         0.006f);
        can_runtime_monitor_poll();
        MotorCheck();
        CapCheck();
        vTaskDelay(6);
    }
}
/**
 * 
 * \return 0:正常 1:异常
 */
uint32_t CheckMotor(Motor *mot, uint32_t CurTime){
    uint32_t status = 0;
    mot->status = 0;
    if(CurTime - mot->TimeStamp > 80){
        mot->status |= (1U << Offline);
        status = 1;
    }
    // if(mot->temperature > 70){
    //     mot->status |= (1U << OverTemp);
    //     status = 1;
    // }
    return status;

}
void MotorCheck(){
    static TickType_t last_motor_buzz = 0;
    TickType_t NowTime = xTaskGetTickCount();
    uint32_t status = 0;
    if(ext_game_robot_status.power_management_chassis_output == 1){
        for(int i=0; i<4; i++){
            Motor *mot = (Motor*)&HipMotor[i];
            status += CheckMotor(mot, NowTime);
            //sprintf((char*)error_char[i + 4], "Hip%d", mot->temperature * ( mot->status | (1U << Offline) ? 1 : -1));
        }
        for(int i=0;i<2;i++){
            Motor *mot = (Motor*)&WheelMotor[i];
            status += CheckMotor(mot, NowTime);
        }
    }

    if((SAFE_MOTOR_OFFLINE_BUZZER_ENABLE != 0U) && status > 0 && (NowTime - last_motor_buzz) > 2000U){
        Buzzer(Buzzer_Warning, false);
        last_motor_buzz = NowTime;
    }
}
/*
* @return 0:fail 1:接收到data
*/
uint32_t JudgeData(){

    if(RefereeDataIsOnline() == 0U){
        JudgeDataDefault();
        //xTimerStart(WarnTimer, 0);
        return 0;
    }
    else{
//        if(xTimerIsTimerActive(WarnTimer) == pdTRUE){
//            xTimerStop(WarnTimer, 0);
//        }
        return 1;
    }

}
void JudgeDataDefault(){
    	ext_game_robot_status.power_management_chassis_output = 1;
        ext_game_robot_status.chassis_power_limit  = 45;
        //ext_power_heat_data.shooter_id1_17mm_cooling_heat = 0; 
}

uint8_t RefereeDataIsOnline(void)
{
    TickType_t now = xTaskGetTickCount();

    return (uint8_t)((pRefereeData->TimeStamp != 0U) &&
                     ((now - pRefereeData->TimeStamp) <= pdMS_TO_TICKS(REFEREE_DATA_TIMEOUT_MS)));
}

uint8_t RefereeChassisPowerOutputEnabled(void)
{
    if (RefereeDataIsOnline() == 0U) {
        return 1U;
    }

    return (uint8_t)(ext_game_robot_status.power_management_chassis_output != 0U);
}

uint8_t wrongwhere[100];
int16_t WrongLine;
void SoftWareError(const char *where, int16_t line){
    
    memcpy(wrongwhere, where, 100 < strlen(where) ? 100 : strlen(where));
	WrongLine = line;
    extern void Motor_off(void);
    Motor_off();
    M3508_CMD(0,0,60,0);
    //enter Fall Status
    if(xPortIsInsideInterrupt()){
        BaseType_t xHigher;
        QACTIVE_POST_FROM_ISR(AO_Class1, Q_NEW_FROM_ISR(QEvt, SwitchR_up_SIG),&xHigher ,NULL);
        portYIELD_FROM_ISR(xHigher);
    }
    else
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SwitchR_up_SIG), NULL);
}
