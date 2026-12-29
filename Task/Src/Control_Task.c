/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "cmsis_os.h"
#include "DM_imu.h"
#include "Control_Task.h"
#include "bsp_uart.h"
#include "Remote_Control.h"
#include "PID.h"
#include "Motor.h"
#include "bsp_can.h"
#include "config.h"
#include "arm_math.h"
#include "Q_math.h"
#include "RLS.h"
#include "Referee_System.h"
#include "Control_Gaimbal_task.h"
#include "Power.h"
#include "rc_vtm_control.h"



#define chassis_spin_speed 2.5     //小陀螺速度（未测试）
#define Transform_Angle 0.0439453125 // 转化为角度值
#define R 0.135
#define sin45 0.70710678118654752440084436210485
float Chassis_RC_Max_Speed = 2.5f;      // Maximum speed from RC input (m/s) 最大速度
float w0, w1, w2, w3;                  // Individual wheel velocities
float aver_vx = 0.0f, aver_vy = 0.0f;  // Average chassis velocities in body frame 以车为轴的速度
float world_vx, world_vy;              // 云台坐标系下的平移速度，沿用原变量名
float* power_out;

float Chassis_Lead_Time_ms = 28.0f;  // Keil Watch 调试，设为 0 关闭提前补偿
float Chassis_Lead_Angle_deg;       // 仅前馈提前角，不含方向闭环

uint8_t Chassis_Dir_Enable = 1U;  // 设为 0 仅关闭方向闭环
float Chassis_Dir_Error_deg;      // 云台系实测方向相对指令的滤波偏角
float Chassis_Dir_Correction_deg;


static void Control_Init(Chassis_Info_Typedef *Chassis_Info);
static void Control_Mode(Chassis_Info_Typedef *Chassis_Info);
static void Chassis_Cal(const Chassis_Info_Typedef *Chassis_Info);
static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info);
static void Control_Chassis_Info_Update(Chassis_Info_Typedef *Chassis_Info);
static void Chassis_Direction_Reset(void);
static float Chassis_Direction_Update(float x, float y, float spin, float rate);


// 变量声明
LowPassFilter1p_Info_TypeDef LPF_ChassisPower;
LowPassFilter1p_Info_TypeDef LPF_Motor[4];
Chassis_Info_Typedef Chassis_Info;

PID_Info_TypeDef Target_Velocity_PID[2];
PID_Info_TypeDef Wheel_Velocity_PID[4];  // Four wheel velocity controllers
PID_Info_TypeDef Chassis_Follow_PID;     // Chassis follow gimbal angle controller

static struct {
    TickType_t tick;
    float spin;
    float rate;
    float error;
    float integral;
} direction;

static float Wheel_0Velocity_PID_Param[PID_PARAMETER_NUM] = {3000.0f, 0.0f, 1200.0f, 0.1f, 0.01f, 50.f, 20000.f};
static float Wheel_1Velocity_PID_Param[PID_PARAMETER_NUM] = {3000.0f, 0.0f, 1200.0f, 0.1f, 0.01f, 50.f, 20000.f};
static float Wheel_2Velocity_PID_Param[PID_PARAMETER_NUM] = {3000.0f, 0.0f, 1200.0f, 0.1f, 0.01f, 50.f, 20000.f};
static float Wheel_3Velocity_PID_Param[PID_PARAMETER_NUM] = {3000.0f, 0.0f, 1200.0f, 0.1f, 0.01f, 50.f, 20000.f};
// 平移外环：两轴独立运算，误差死区 0.003 m/s，单轴修正限幅 0.10 m/s。
static float Translation_PID_Param[PID_PARAMETER_NUM] = {4.2, 0.4f, 0.0f, 0.0f, 0.003f, 0.7f, 1.0f };
// Chassis follow gimbal control parameters
static float Chassis_Follow_PID_Param[PID_PARAMETER_NUM] = {20.f, 0.0f, 10.0f, 0.f, 0.f, 0.f, 1200.f};

TickType_t Control_Task_SysTick = 0;




void Control_Task(void const *argument)
{
	/* USER CODE BEGIN Control_Task */

	Control_Init(&Chassis_Info);
	Manager_init(&manager,INFANTRY,RLS_ENABLE,1,1,4.495f);//初始化功率计算的参数
	energy_init(&manager,25.5,229.5f,75.0f);
	

	/* Infinite loop */
	for (;;)
	{

		manager.powerBuff = Super_C_Msg.capEnergy;//超电能量
		energy_control(&manager,5.0,0.001);//能量环控制（得到功率阈值）
		Control_Task_SysTick = osKernelSysTick();
		Control_Mode(&Chassis_Info);
		Control_Measure_Update(&Chassis_Info);
		Chassis_Cal(&Chassis_Info);
		Control_Target_Update(&Chassis_Info);
		Control_Chassis_Info_Update(&Chassis_Info);
		// VOFA I0/I1：车体系平移速度 (m/s)，I2：云台相对底盘角度 (rad)。
		USART_Vofa_Justfloat_Transmit(aver_vx, aver_vy,0);
		osDelay(1);
	}
}
/* USER CODE END Control_Task */
static void Control_Init(Chassis_Info_Typedef *Chassis_Info){  //初始化
    Chassis_Direction_Reset();
//		LowPassFilter1p_Init(&LPF_ChassisPower,0.7);
//	
		PID_Init(&Wheel_Velocity_PID[0], PID_POINT_FRIST, Wheel_0Velocity_PID_Param);
    PID_Init(&Wheel_Velocity_PID[1], PID_POINT_FRIST, Wheel_1Velocity_PID_Param);
    PID_Init(&Wheel_Velocity_PID[2], PID_POINT_FRIST, Wheel_2Velocity_PID_Param);
    PID_Init(&Wheel_Velocity_PID[3], PID_POINT_FRIST, Wheel_3Velocity_PID_Param);
    PID_Init(&Target_Velocity_PID[0], PID_POSITION, Translation_PID_Param);
    PID_Init(&Target_Velocity_PID[1], PID_POSITION, Translation_PID_Param);
    // Initialize chassis follow gimbal PID controller
    PID_Init(&Chassis_Follow_PID, PID_ANGLE, Chassis_Follow_PID_Param);
    
    // Initialize motor output values to zero
    Chassis_Info->SendValue[0] = 0;
    Chassis_Info->SendValue[1] = 0;
    Chassis_Info->SendValue[2] = 0;
    Chassis_Info->SendValue[3] = 0;


    // Set pointer to gimbal angle for chassis following
    Chassis_Info->Chassis_Follow_Gimbal_Angle_TM = &(Control_Gimbal_Info.Measure.Yaw_Motor_Angle);
	
}

static void Control_Mode(Chassis_Info_Typedef *Chassis_Info){
	// 模式选择   1,3,2
		if((vtm_rc_data.key& KEY_PRESSED_OFFSET_E)||(vtm_rc_data.key& KEY_PRESSED_OFFSET_Q))
		remote_ctrl.rc.s[1] = 2;  //QE按下，进入小陀螺
		
		switch (remote_ctrl.rc.s[1]){
		case 1: // 第一位为1的情况
			{Chassis_Info->Type = chassis_spin;}
			break;
		case 3: // 第一位为3的情况
			{Chassis_Info->Type = chassis_mode;}
			break;

		case 2: // 第一位为2的情况
			{Chassis_Info->Type = sleep;}
			break;
		}
	}



static void Control_Measure_Update(Chassis_Info_Typedef *Chassis_Info){

	 // Convert motor RPM to linear velocity (m/s)
    // Conversion factor: /60 * 2 * π * (wheel_radius) / reduction_ratio
    const float RPM_TO_MPS = 0.00038718;  // Conversion factor
    
    Chassis_Info->Measure.Wheel_Velocity[0] = Motor_chassis[0].Data.Velocity * RPM_TO_MPS;
    Chassis_Info->Measure.Wheel_Velocity[1] = Motor_chassis[1].Data.Velocity * RPM_TO_MPS;
    Chassis_Info->Measure.Wheel_Velocity[2] = Motor_chassis[2].Data.Velocity * RPM_TO_MPS;
    Chassis_Info->Measure.Wheel_Velocity[3] = Motor_chassis[3].Data.Velocity * RPM_TO_MPS;
    
		Chassis_Info->ChassisYaw.angle  =  *Chassis_Info->Chassis_Follow_Gimbal_Angle_TM;
		Chassis_Info->ChassisYaw.sin_angle = arm_sin_f32(*Chassis_Info->Chassis_Follow_Gimbal_Angle_TM);
		Chassis_Info->ChassisYaw.cos_angle = arm_cos_f32(*Chassis_Info->Chassis_Follow_Gimbal_Angle_TM);
		Chassis_Info->ChassisYaw.rate = Control_Gimbal_Info.Measure.Yaw_Motor_Gyro;
	
    // Calculate average chassis velocity (for monitoring)
    Chassis_Info->Measure.velTheta = (Chassis_Info->Measure.Wheel_Velocity[0] + 
                                             Chassis_Info->Measure.Wheel_Velocity[1] + 
                                             Chassis_Info->Measure.Wheel_Velocity[2] + 
                                             Chassis_Info->Measure.Wheel_Velocity[3]) / 4.0f;
	

}

static void Chassis_Cal(const Chassis_Info_Typedef *Chassis_Info)
{
    w0 = Chassis_Info->Measure.Wheel_Velocity[0];
    w1 = Chassis_Info->Measure.Wheel_Velocity[1];
    w2 = Chassis_Info->Measure.Wheel_Velocity[2];
    w3 = Chassis_Info->Measure.Wheel_Velocity[3];

    // 与下方四轮分配的轮序、符号和速度尺度一致。
    aver_vx = (-w0 + w1 + w2 - w3) * 0.25f;
    aver_vy = ( w0 + w1 - w2 - w3) * 0.25f;

    // 车体 -> 云台，使用目标变换的转置矩阵。
    world_vx = Chassis_Info->ChassisYaw.cos_angle * aver_vx - Chassis_Info->ChassisYaw.sin_angle * aver_vy;
    world_vy = Chassis_Info->ChassisYaw.sin_angle * aver_vx + Chassis_Info->ChassisYaw.cos_angle * aver_vy;
}

static void Control_Target_Update(Chassis_Info_Typedef *Chassis_Info)
{
    float Set_velX = 0.0f;
    float Set_velY = 0.0f;

#if VTM_ON
    const float current_key_speed = (vtm_rc_data.key & KEY_PRESSED_OFFSET_SHIFT) ?
                                    KEY_SHIFT_SPEED_MAX_MAX : KEY_MAX_SPEED_MAX;
    if (vtm_rc_data.key & KEY_PRESSED_OFFSET_W) Set_velY += current_key_speed;
    if (vtm_rc_data.key & KEY_PRESSED_OFFSET_S) Set_velY -= current_key_speed;
    if (vtm_rc_data.key & KEY_PRESSED_OFFSET_A) Set_velX -= current_key_speed;
    if (vtm_rc_data.key & KEY_PRESSED_OFFSET_D) Set_velX += current_key_speed;
#else
    Set_velX = (float)remote_ctrl.rc.ch[2] / 660.0f * Chassis_RC_Max_Speed;
    Set_velY = -(float)remote_ctrl.rc.ch[3] / 660.0f * Chassis_RC_Max_Speed;
#endif

    Set_velX = Utils_Math_clamp(Set_velX, -KEY_SHIFT_SPEED_MAX_MAX, KEY_SHIFT_SPEED_MAX_MAX);
    Set_velY = Utils_Math_clamp(Set_velY, -KEY_SHIFT_SPEED_MAX_MAX, KEY_SHIFT_SPEED_MAX_MAX);

    if (Chassis_Info->Type == chassis_follow_gimbal) {
        Chassis_Info->Target.velTheta = -PID_Calculate(&Chassis_Follow_PID, 0.0f, -Chassis_Info->ChassisYaw.angle);
    } else if (Chassis_Info->Type == chassis_mode) {
        Chassis_Info->Target.velTheta = -(float)remote_ctrl.rc.ch[4] / 660.0f * Chassis_RC_Max_Speed;
        if (fabsf(Chassis_Info->Target.velTheta) < CHASSIS_ROTATION_DEADBAND)
            Chassis_Info->Target.velTheta = 0.0f;
    } else if (Chassis_Info->Type == chassis_spin) {
        Chassis_Info->Target.velTheta = chassis_spin_speed;
    } else {
        Chassis_Info->Target.velTheta = 0.0f;
        Set_velX = 0.0f;
        Set_velY = 0.0f;
    }

    // 拨轮旋转和小陀螺时，给云台系平移指令叠加负反馈。纯旋转时外环的平移设定值为零。
    // 无旋转指令时保留原有直行和停车制动，避免外环反向给速干扰停车增益。
    float Target_velX = Set_velX;
    float Target_velY = Set_velY;
    float lead = 0.0f;
    if (fabsf(Chassis_Info->Target.velTheta) >= CHASSIS_ROTATION_DEADBAND) {
        Target_velX += PID_Calculate(&Target_Velocity_PID[0], Set_velX, world_vx);
        Target_velY += PID_Calculate(&Target_Velocity_PID[1], Set_velY, world_vy);
        Target_velX = Utils_Math_clamp(Target_velX, -KEY_SHIFT_SPEED_MAX_MAX, KEY_SHIFT_SPEED_MAX_MAX);
        Target_velY = Utils_Math_clamp(Target_velY, -KEY_SHIFT_SPEED_MAX_MAX, KEY_SHIFT_SPEED_MAX_MAX);

        // 用原始平移指令判断是否行走，避免提前旋转原地自转时的纠偏量。
        const float lead_ms = Chassis_Lead_Time_ms;
        if ((Set_velX != 0.0f || Set_velY != 0.0f) && lead_ms > 0.0f &&
            isfinite(lead_ms) && isfinite(Chassis_Info->ChassisYaw.rate)) {
            lead = Utils_Math_clamp(Chassis_Info->ChassisYaw.rate * (0.001f * lead_ms),
                                    -CHASSIS_LEAD_LIMIT_RAD, CHASSIS_LEAD_LIMIT_RAD);
        }
    } else {
        Target_Velocity_PID[0].PID_Calc_Clear(&Target_Velocity_PID[0]);
        Target_Velocity_PID[1].PID_Calc_Clear(&Target_Velocity_PID[1]);
    }

    // 只预测轮速响应时的目标方向。反馈和 VOFA 始终使用当前实测角。
    Chassis_Lead_Angle_deg = lead * RadiansToDegrees;
    // 云台到车体的变换旋转负角度，正偏差需加大变换角，实际指令向反方向修正。
    lead += Chassis_Direction_Update(Set_velX, Set_velY, Chassis_Info->Target.velTheta, Chassis_Info->ChassisYaw.rate);
    const float c = (lead == 0.0f) ? Chassis_Info->ChassisYaw.cos_angle : arm_cos_f32(Chassis_Info->ChassisYaw.angle + lead);
    const float s = (lead == 0.0f) ? Chassis_Info->ChassisYaw.sin_angle : arm_sin_f32(Chassis_Info->ChassisYaw.angle + lead);
    Chassis_Info->Target.velX =  c * Target_velX + s * Target_velY;
    Chassis_Info->Target.velY = -s * Target_velX + c * Target_velY;
}

/*传入最后的输入值*/		
static void Control_Chassis_Info_Update(Chassis_Info_Typedef *Chassis_Info)
{

    // 全向轮逆运动学，按 201、202、203、204 的顺序分配。
    Chassis_Info->Target.Wheel_Velocity[0] = -Chassis_Info->Target.velX + 
                                                     Chassis_Info->Target.velY + 
                                                     Chassis_Info->Target.velTheta;
    Chassis_Info->Target.Wheel_Velocity[1] = Chassis_Info->Target.velX + 
                                                     Chassis_Info->Target.velY + 
                                                     Chassis_Info->Target.velTheta;
    Chassis_Info->Target.Wheel_Velocity[2] = Chassis_Info->Target.velX - 
                                                     Chassis_Info->Target.velY + 
                                                     Chassis_Info->Target.velTheta;
    Chassis_Info->Target.Wheel_Velocity[3] = -Chassis_Info->Target.velX  - 
                                                     Chassis_Info->Target.velY + 
                                                     Chassis_Info->Target.velTheta;

    // 边转边走时单轮会周期性过零，保持行驶增益，避免误触发停车制动。
     bool rotating = fabsf(Chassis_Info->Target.velTheta) >= CHASSIS_ROTATION_DEADBAND;
    for (int i = 0; i < 4; i++) {
        if (!rotating && fabsf(Chassis_Info->Target.Wheel_Velocity[i]) < 0.05f) {
            Wheel_Velocity_PID[i].Param.KP = 4000.0f + 2000.0f / (1.0f + 8.0f * fabsf(Chassis_Info->Measure.Wheel_Velocity[i]));
        } else {
            Wheel_Velocity_PID[i].Param.KP = 3000.0f;
        }
    }
    // Calculate PID outputs for each wheel
    PID_Calculate(&Wheel_Velocity_PID[0], Chassis_Info->Target.Wheel_Velocity[0], 
                  Chassis_Info->Measure.Wheel_Velocity[0]);
    PID_Calculate(&Wheel_Velocity_PID[1], Chassis_Info->Target.Wheel_Velocity[1], 
                  Chassis_Info->Measure.Wheel_Velocity[1]);
    PID_Calculate(&Wheel_Velocity_PID[2], Chassis_Info->Target.Wheel_Velocity[2], 
                  Chassis_Info->Measure.Wheel_Velocity[2]);
    PID_Calculate(&Wheel_Velocity_PID[3], Chassis_Info->Target.Wheel_Velocity[3], 
                  Chassis_Info->Measure.Wheel_Velocity[3]);
		
		float Output[4];
		float Velocity[4];
		float Set[4];
		float dianliu[4];
		for(int i = 0;i<4;i++)
		{
			Output[i] = (int16_t)(Wheel_Velocity_PID[i].Output);
			Velocity[i] = Motor_chassis[i].Data.Velocity;
			Set[i] = Chassis_Info->Target.Wheel_Velocity[i];
			dianliu[i] = Motor_chassis[i].Data.Current;

		}
		
		power_out = Power_task(powerObjs,Output,dianliu,Velocity,Set,20000);
		
    Chassis_Info->SendValue[0] = power_out[0];//(int16_t)(Wheel_Velocity_PID[0].Output);
		Chassis_Info->SendValue[1] = power_out[1];//(int16_t)(Wheel_Velocity_PID[1].Output);
		Chassis_Info->SendValue[2] = power_out[2];//(int16_t)(Wheel_Velocity_PID[2].Output);
		Chassis_Info->SendValue[3] = power_out[3];//(int16_t)(Wheel_Velocity_PID[3].Output);
    // Safety: zero outputs in sleep mode
    if (Chassis_Info->Type == sleep) {
        Chassis_Info->SendValue[0] = 0;
        Chassis_Info->SendValue[1] = 0;
        Chassis_Info->SendValue[2] = 0;
        Chassis_Info->SendValue[3] = 0;
    }
}


static void Chassis_Direction_Reset(void)
{
    memset(&direction, 0, sizeof(direction));
    Chassis_Dir_Error_deg = 0.0f;
    Chassis_Dir_Correction_deg = 0.0f;
}

static float Chassis_Direction_Update(float x, float y, float spin, float rate)
{
    // 方向误差取自原始指令和当前轮速，避免把提前角或外环输出当成参考方向。
    float dot = x * world_vx + y * world_vy;
    float cross = x * world_vy - y * world_vx;
    if (!Chassis_Dir_Enable || remote_ctrl.rc_lost || remote_ctrl.rc.s[1] == 0U ||
        fabsf(spin) < CHASSIS_ROTATION_DEADBAND || !isfinite(rate) || fabsf(rate) < 0.5f ||
        x * x + y * y < 0.30f * 0.30f ||
        world_vx * world_vx + world_vy * world_vy < 0.20f * 0.20f ||
        !isfinite(dot) || !isfinite(cross) || dot <= 0.0f || fabsf(cross) > 0.57735027f * dot) {
        // 低速、反向或偏差超过 30 度时不积累方向误差。
        Chassis_Direction_Reset();
        return 0.0f;
    }

    const TickType_t ticks = Control_Task_SysTick - direction.tick;
    float dt = (float)ticks / (float)configTICK_RATE_HZ;
    if (direction.spin * spin <= 0.0f || direction.rate * rate <= 0.0f || dt > 0.020f) {
        Chassis_Direction_Reset();
        direction.spin = spin;
        direction.rate = rate;
        direction.tick = Control_Task_SysTick;
        return 0.0f;
    }
    direction.tick = Control_Task_SysTick;
    direction.error += dt / (CHASSIS_DIR_TAU_S + dt) * (atan2f(cross, dot) - direction.error);    //低通滤波
    Chassis_Dir_Error_deg = direction.error * RadiansToDegrees;

    float error = direction.error - Utils_Math_clamp(direction.error,
                                    -CHASSIS_DIR_DEADBAND_RAD, CHASSIS_DIR_DEADBAND_RAD);
    float p = CHASSIS_DIR_KP * error;
    float limit = CHASSIS_DIR_LIMIT_RAD;
    if ((error > 0.0f && p + direction.integral < limit) ||
        (error < 0.0f && p + direction.integral > -limit)) {
        direction.integral = Utils_Math_clamp(direction.integral + CHASSIS_DIR_KI * error * dt,
                                               -limit, limit);
    }
    float correction = Utils_Math_clamp(p + direction.integral, -limit, limit);
    Chassis_Dir_Correction_deg = correction * RadiansToDegrees;
    return correction;
}






