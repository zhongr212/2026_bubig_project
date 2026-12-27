#include "cmsis_os.h"
#include "arm_math.h"
#include "Control_Gaimbal_task.h"
#include "Motor.h"
#include "INS_Task.h"
#include "DM_IMU.h"
#include "Remote_Control.h"
#include "bsp_pwm.h"
#include "Kalman_Filter.h"
#include "PID.h"
#include "bsp_uart.h"
#include "rc_vtm_control.h"
#include  "slidingmode.h"

//#include "aiming.h"

/* Internal Control Function Prototypes --------------------------------------*/
static void Control_Init(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);
static void Control_Measure_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);
static void Control_Target_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info, float dt);
static void Control_Mode_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);
static void Control_Gimbal_Info_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);


void Yaw_Target_SineGenerator(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);
/* Gimbal Control Mode Function Prototypes -----------------------------------*/
void Control_Gimbal_Remote(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);
void Yaw_Angle_Comp_Reset(void);


/* Gimbal Control Mode Function Prototypes -----------------------------------*/
void Control_Gimbal_Remote(Control_Gimbal_Info_Typedef *Control_Gimbal_Info);


/* Global Variables ----------------------------------------------------------*/
Control_Gimbal_Info_Typedef Control_Gimbal_Info;  // Main gimbal control information structure

/* PID Controller Parameters -------------------------------------------------*/
// Pitch axis control parameters [KP, KI, KD, Alpha, Deadband, I_MAX, Output_MAX, I_Variable_Speed_A ,I_Variable_Speed_B ,KF, ]
static float Pitch_Angle_PID_Param[10] = {6.5f, 0.007f, 18.0f, 0.0f, 0.0f, 5.f, 7.5f, 0.0272f, 0.4363f, 0.0f};
static float Pitch_Velocity_Param[10] = {2500.0f, 40.0f, 200.0f, 0.0f, 0.0f, 2000.0f, 25000.f, 2.5f, 0.25f, 0};


// Lower yaw axis control parameters     p      i     d    a     d     im   om     A      B        KF
static float Yaw_Angle_PID_Param[10] = {7.2f, 0.02f, 1.2f, 0.0f, 0.0f, 0.8f, 20.0f, 0.1f, 0.4363f, 0.0f};
static float Yaw_Velocity_PID_Param[10] = {0.35f, 0.04500f, 0.5f, 0.0f, 0.0f, 1.1f, 10.0f, 0.5f, 0.1f, 0};
static float Yaw_SYM_Velocity_PID_Param[10] = {0.75f, 0.04500f, 0.5f, 0.0f, 0.0f, 0.5f, 10.0f, 0.5f, 0.1f, 0};



static float Yaw_CompSYM_PID_Param[10] = {6.f, 4.f, 0.f, 0.0f, 4.0f,5.0f, 0.0f, 0.f, 0.f, 0};
#define YAW_ERR_WINDOW_SIZE       50U
#define YAW_PI_ON_VAR_MIN         0.0008f
#define YAW_PI_ON_VAR_MAX         1.9f
#define YAW_PI_OFF_VAR_LOW        0.0003f
#define YAW_PI_OFF_VAR_HIGH       2.0f
#define YAW_PI_ENTER_WINDOWS      300U  /* 300 ms at 1 kHz */
#define YAW_PI_EXIT_WINDOWS       25U   /* 25 ms at 1 kHz */
#define YAW_PI_BLEND_STEP         0.01f

#define YAW_RC_RATE_FILTER_TAU    0.020f     /* s */
#define PITCH_SMC_INERTIA         0.009f     /* kg m^2 */
#define PITCH_SMC_VOLTAGE_LIMIT   10000.0f   /* GM6020 0x1FF counts, protocol limit 25000 */
/* Local voltage fit from the Pitch log, scaled down for feedback delay. */
#define PITCH_SMC_COUNTS_PER_NM   (6610.0f * 0.42f)
#define PITCH_RC_ANGLE_FILTER_TAU 0.006f     /* s, mouse */
#define PITCH_RC_FRAME_TIME       0.014f     /* s, stick update interval in VOFA capture */
#define PITCH_RC_RATE_FILTER_TAU  0.020f     /* s */
#define PITCH_RC_RATE_MAX         1.0f       /* rad/s, reference for error_dot = speed - rate */
#define PITCH_RC_LIMIT_TAU        0.040f     /* s, taper outward reference speed near either stop */
#define PITCH_SMC_ANGLE_TAU       0.004f     /* s */
#define PITCH_SMC_SPEED_TAU       0.001f     /* s */

typedef enum {
    YAW_COMP_SMC_ONLY = 0,
    YAW_COMP_SMC_PI
} Yaw_Comp_State_e;

static float yaw_error_buf[YAW_ERR_WINDOW_SIZE];
static uint16_t yaw_error_index = 0U;
static uint16_t yaw_error_count = 0U;
static float yaw_error_sum = 0.0f;
static float yaw_error_sum_sq = 0.0f;
static uint16_t yaw_pi_enter_count = 0U;
static uint16_t yaw_pi_exit_count = 0U;
static float yaw_pi_blend = 0.0f;
static uint8_t yaw_pi_reset_pending = 0U;
static Yaw_Comp_State_e yaw_comp_state = YAW_COMP_SMC_ONLY;



/* PID Controller Instances --------------------------------------------------*/
PID_Info_TypeDef Pitch_Angle_PID;      // Pitch angle position controller
PID_Info_TypeDef Pitch_Velocity_PID;   // Pitch velocity controller

PID_Info_TypeDef Yaw_Angle_PID;   // Lower yaw angle position controller
PID_Info_TypeDef Yaw_Velocity_PID;// Lower yaw velocity controller
PID_Info_TypeDef Yaw_SYM_Velocity_PID;// Lower yaw velocity controller

PID_Info_TypeDef Yaw_CompSYM_PID;// Lower yaw velocity controller

/* Kalman Filter Instances for Sensor Fusion --------------------------------*/
// Vision-based measurement filters
KFPTypeS kfp_yaw_vision = {0.02, 0, 0.01, 0.1, 0};        // Vision yaw angle filter
KFPTypeS kfp_pitch_vision = {0.02, 0, 0.01, 0.1, 0};      // Vision pitch angle filter

// IMU-based measurement filters
KFPTypeS kfp_yaw_imuangle = {0.02, 0, 0.001, 2, 0};  // yaw IMU angle filter
KFPTypeS kfp_yaw_imuspeed = {0.02, 0, 0.001, 1, 0};  // yaw IMU speed filter

// Motor encoder-based measurement filters
KFPTypeS kfp_pitch_angle = {0.02, 0, 0.001, 2, 0};        // Pitch motor angle filter
KFPTypeS kfp_pitch_speed = {0.02, 0, 0.001, 1, 0};        // Pitch motor speed filter
KFPTypeS kfp_yaw_angle = {0.02, 0, 0.001, 2, 0};     // yaw motor angle filter
KFPTypeS kfp_yaw_speed = {0.002, 0, 0.01, 1, 0};     // yaw motor speed filter

KFPTypeS kfp_yaw_accel = {0.002, 0, 0.001, 2, 0};   
KFPTypeS kfp_pitch_accel = {0.002, 0, 0.001, 2, 0};   

/* Gimbal Mechanical Parameters and Limits -----------------------------------*/
static float Yaw_MidPoint_MotorAngle =-0.70012f;// 1.60914588;    // Lower yaw motor mechanical midpoint (rad)  记得测试更改 机械0角度
static float Pitch_MidPoint_MotorAngle = 0.7156020382f;    // Pitch motor mechanical midpoint (rad) 记得测试更改 机械0角度
static float Pitch_LimitMax_Angle = 0.157228206f;            // Maximum pitch angle limit (rad)  记得测试更改，机械限幅pitch
static float Pitch_LimitMin_Angle = -0.388854027f;          // Minimum pitch angle limit (rad)


/**
云台主任务函数
 */
void Control_GIMBAL_Task(void const * argument) 
{
    /* USER CODE BEGIN Control_Task */
    vTaskDelay(1000);  // Initial delay for system stabilization
    TickType_t last_tick;
    Control_Init(&Control_Gimbal_Info);  // Initialize gimbal control system

	YawSMC(&SMC_control_yaw,1080,0,1060,0,0.000008,21,27,15,0.0000177,1000); // c  k  ref error_esp q p u_max j epsilon  测试速控
	YawSMC(&SMC_control_pitch,120,0,50,0,0.000008,21,27,15,0.003,0); // c  k  ref error_esp q p u_max j epsilon 
	YawSMC(&SMC_control_yaw_t,37.f,5.5f,10.,0.0f,0.001f,20.0f,27.0f,12.0f,0.01f,1.5f); // c  k  ref error_esp q p u_max j epsilon 
	YawSMC(&SMC_control_yaw_alone,14.f,0.f,21.f,0.0f,0.0001f,21.0f,27.0f,10.0f,0.0408f,10.0f);
    /* Keep the same torque-domain SMC as Yaw, with the voltage limit referred to its output. */
    YawSMC(&SMC_control_pitch_alone, 54.0f, 0.0f, 105.0f, 0.0f, 0.0f,
           21.0f, 27.0f, PITCH_SMC_VOLTAGE_LIMIT / PITCH_SMC_COUNTS_PER_NM,
           PITCH_SMC_INERTIA, 30.0f);
    last_tick = osKernelSysTick() - 1U;
	
			/* Infinite control loop */
    for(;;) 
    {
        const TickType_t now = osKernelSysTick();
        const float dt = (float)(now - last_tick) / (float)configTICK_RATE_HZ;
        last_tick = now;
//				Control_Gimbal_Info.Type = GIMBAL_SLEEP;
        // Execute control loop sequence
        Control_Measure_Update(&Control_Gimbal_Info);     // Update sensor measurements with filtering
        Control_Mode_Update(&Control_Gimbal_Info);        // Update control mode based on RC input
        Control_Target_Update(&Control_Gimbal_Info, dt);  // Update target positions and velocities
        Control_Gimbal_Info_Update(&Control_Gimbal_Info); // Calculate and update motor outputs
//        USART_Vofa_Justfloat_Transmit(Control_Gimbal_Info.Target.Yaw_Angle,
//                                     Control_Gimbal_Info.Measure.Yaw_IMU_Angle,
//                                     Control_Gimbal_Info.Measure.Yaw_IMU_Gyro);
			
        osDelay(1);  // 1ms delay for 1kHz control frequency
    }
}

/**
 * @brief Initialize gimbal control system parameters and controllers
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
static void Control_Init(Control_Gimbal_Info_Typedef *Control_Gimbal_Info) 
{
    // Initialize PID controllers with anti-windup configuration
    PID_Init(&Pitch_Angle_PID, PID_ANTI_WINDUP, Pitch_Angle_PID_Param);
    PID_Init(&Pitch_Velocity_PID, PID_ANTI_WINDUP, Pitch_Velocity_Param);

    PID_Init(&Yaw_Angle_PID, PID_ANTI_WINDUP_DEGREE, Yaw_Angle_PID_Param);
    PID_Init(&Yaw_Velocity_PID, PID_ANTI_WINDUP, Yaw_Velocity_PID_Param);
		PID_Init(&Yaw_SYM_Velocity_PID, PID_ANTI_WINDUP, Yaw_SYM_Velocity_PID_Param);
	
		PID_Init(&Yaw_CompSYM_PID, PID_ANGLE, Yaw_CompSYM_PID_Param);
		Yaw_Angle_Comp_Reset();
		
	
    // Initialize target positions to zero
    Control_Gimbal_Info->Target.Pitch_Angle = 0;
    Control_Gimbal_Info->Target.Yaw_Angle = 0;

    Control_Gimbal_Info->Type = GIMBAL_SLEEP;  // Start in sleep mode
    


    // Initialize motor output values to zero
    Control_Gimbal_Info->SendValue_yaw = 0;
    Control_Gimbal_Info->SendValue_pitch= 0;
    
}

/**
 * @brief Update sensor measurements with Kalman filtering
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
static void Control_Measure_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info) 
{
    // Update pitch axis measurements with filtering
    Control_Gimbal_Info->Measure.Pitch_Motor_Angle = KalmanFilter(&kfp_pitch_angle, Pich_Motor.Data.Angle / 180.f * PI) - Pitch_MidPoint_MotorAngle;
    Control_Gimbal_Info->Measure.Pitch_Motor_Gyro = KalmanFilter(&kfp_pitch_speed, (float)Pich_Motor.Data.Velocity * 2.0f * PI / 60.0f );

    // Update yaw axis IMU measurements with filtering
    Control_Gimbal_Info->Measure.Yaw_IMU_Angle = INS_Info.Yaw_Angle / 180.f * PI;
    Control_Gimbal_Info->Measure.Yaw_IMU_Gyro = INS_Info.Yaw_Gyro /180.f * PI;

    // Update lower yaw motor measurements with filtering
    Control_Gimbal_Info->Measure.Yaw_Motor_Gyro = (float)DM_Yaw_Motor.Data.Velocity;  // rad/s
    Control_Gimbal_Info->Measure.Yaw_Motor_Angle = (float)DM_Yaw_Motor.Data.Angle- Yaw_MidPoint_MotorAngle;

    // Normalize angles to [-π, π] range
    while (Control_Gimbal_Info->Measure.Yaw_Motor_Angle > PI) Control_Gimbal_Info->Measure.Yaw_Motor_Angle -= 2 * PI;
    while (Control_Gimbal_Info->Measure.Yaw_Motor_Angle < -PI) Control_Gimbal_Info->Measure.Yaw_Motor_Angle += 2 * PI;
    
   
    while (Control_Gimbal_Info->Measure.Yaw_IMU_Angle > PI) Control_Gimbal_Info->Measure.Yaw_IMU_Angle -= 2 * PI;
    while (Control_Gimbal_Info->Measure.Yaw_IMU_Angle < -PI) Control_Gimbal_Info->Measure.Yaw_IMU_Angle += 2 * PI;
	

	
	
}

/* Keep the original Kalman channels for VOFA and the other modes.
 * Use lower-latency GM6020 feedback only for the direct voltage loop. */
static void Pitch_IMU_Input_Update(Control_Gimbal_Info_Typedef *info, float dt, bool entering)
{
    SMC *pitch = &SMC_control_pitch_alone;
    const float angle = Pich_Motor.Data.Angle / 180.0f * PI - Pitch_MidPoint_MotorAngle;
    const float speed = (float)Pich_Motor.Data.Velocity * 2.0f * PI / 60.0f;
    float rate = 0.0f;
#if !VTM_ON
    static float stick_target;
    static float ramp_left;
#endif

    if (entering) {
#if !VTM_ON
        stick_target = info->Target.Pitch_Angle;
        ramp_left = 0.0f;
#endif
        pitch->target = info->Target.Pitch_Angle;
        pitch->angle = angle;
        pitch->ang_vel = speed;
    } else {
#if VTM_ON
        /* Smooth RC packet steps inside the SMC only. VOFA keeps the clipped setpoint. */
        const float step = dt / (PITCH_RC_ANGLE_FILTER_TAU + dt)
                         * (info->Target.Pitch_Angle - pitch->target_last);
        pitch->target = pitch->target_last + step;
#else
			//
        /* Interpolate each stick packet over one frame. VOFA keeps the clipped setpoint. */
        if (info->Target.Pitch_Angle != stick_target) {
            stick_target = info->Target.Pitch_Angle;
            ramp_left = PITCH_RC_FRAME_TIME;
        }
        if (ramp_left > dt) {
            pitch->target = pitch->target_last
                          + (stick_target - pitch->target_last) * (dt / ramp_left);
            ramp_left -= dt;
        } else {
            pitch->target = stick_target;
            ramp_left = 0.0f;
        }
        const float step = pitch->target - pitch->target_last;//软件模拟值缓慢变化，减少跳变情况
#endif
        rate = (PITCH_RC_RATE_FILTER_TAU * info->Target.Pitch_Velocity + step)
             / (PITCH_RC_RATE_FILTER_TAU + dt);//一阶滤波计算目标速度
        VAL_LIMIT(rate, -PITCH_RC_RATE_MAX, PITCH_RC_RATE_MAX);
        /* Reduce only the outward reference speed near a travel limit. */
        VAL_LIMIT(rate, (Pitch_LimitMin_Angle - pitch->target) / PITCH_RC_LIMIT_TAU,
                        (Pitch_LimitMax_Angle - pitch->target) / PITCH_RC_LIMIT_TAU);
        pitch->angle += dt / (PITCH_SMC_ANGLE_TAU + dt) * (angle - pitch->angle);
        pitch->ang_vel += dt / (PITCH_SMC_SPEED_TAU + dt) * (speed - pitch->ang_vel);//独立一阶滤波计算速度，加速度
    }

    info->Target.Pitch_Velocity = rate;
    info->Target.Pitch_Acceleration = 0.0f;
}

/**
 * @brief Update target positions based on control mode and input sources
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
static void Control_Target_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info, float dt)
{
    static Control_Gimbal_Mode_Type_e last_type = GIMBAL_SLEEP;

    if (Control_Gimbal_Info->Type == GIMBAL_SLEEP) 
    {
        // Sleep mode: zero all targets
        Control_Gimbal_Info->Target.Pitch_Angle = 0;
        Control_Gimbal_Info->Target.Yaw_Angle = 0;
    }

    else if (Control_Gimbal_Info->Type == GIMBAL_REMOTE_IMU) 
    {
			#if VTM_ON
				float pitch_add;
				float yaw_step;
				pitch_add = vtm_rc_data.mouse.y*-0.000050733f;
				Control_Gimbal_Info->Target.Pitch_Angle += pitch_add;
				yaw_step = vtm_rc_data.mouse.x *  -0.000025733f;
			#else
			
				Control_Gimbal_Info->Target.Pitch_Angle = remote_ctrl.rc.ch[1] * 0.0007f ; 
				int yaw_rc = remote_ctrl.rc.ch[0];
				float yaw_step = (abs(yaw_rc) < 10) ? 0.0f : yaw_rc * -0.000005f;
       
			
			#endif

        float yaw_rate_command = yaw_step / dt;
        float yaw_rate = (last_type == GIMBAL_REMOTE_IMU)
                         ? Control_Gimbal_Info->Target.Yaw_Velocity : 0.0f;

        Control_Gimbal_Info->Target.Yaw_Angle += yaw_step;
				
        yaw_rate += (dt / (YAW_RC_RATE_FILTER_TAU + dt)) * (yaw_rate_command - yaw_rate);
        Control_Gimbal_Info->Target.Yaw_Velocity = yaw_rate;
        
				Control_Gimbal_Info->Target.Yaw_Acceleration = 0.0f;
				
				VAL_LIMIT(Control_Gimbal_Info->Target.Pitch_Angle, Pitch_LimitMin_Angle,Pitch_LimitMax_Angle );
			
        Pitch_IMU_Input_Update(Control_Gimbal_Info, dt, last_type != GIMBAL_REMOTE_IMU);
    }
		else if(Control_Gimbal_Info->Type == GIMBAL_REMOTE_UPPER)
		{
			
		Control_Gimbal_Info->Target.Pitch_Angle = Control_Gimbal_Info->upper_data.pitch_angle;
		Control_Gimbal_Info->Target.Pitch_Velocity =Control_Gimbal_Info->upper_data.pitch_speed;
		Control_Gimbal_Info->Target.Pitch_Acceleration =KalmanFilter(&kfp_pitch_accel, Control_Gimbal_Info->upper_data.pitch_acc);
		Control_Gimbal_Info->Target.Yaw_Angle = Control_Gimbal_Info->upper_data.yaw_angle;
		Control_Gimbal_Info->Target.Yaw_Velocity =Control_Gimbal_Info->upper_data.yaw_speed;
		Control_Gimbal_Info->Target.Yaw_Acceleration =KalmanFilter(&kfp_yaw_accel, Control_Gimbal_Info->upper_data.yaw_acc);
		VAL_LIMIT(Control_Gimbal_Info->Target.Pitch_Angle, Pitch_LimitMin_Angle,Pitch_LimitMax_Angle );	
		SMC_control_yaw_t.target = Control_Gimbal_Info->Target.Yaw_Angle;
		SMC_control_pitch.target = Control_Gimbal_Info->Target.Pitch_Angle;
		
		}
    // Normalize lower yaw target angle to [-π, π] range
    while (Control_Gimbal_Info->Target.Yaw_Angle > PI) Control_Gimbal_Info->Target.Yaw_Angle -= 2 * PI;
    while (Control_Gimbal_Info->Target.Yaw_Angle < -PI) Control_Gimbal_Info->Target.Yaw_Angle += 2 * PI;
    
    last_type = Control_Gimbal_Info->Type;  // Record current mode for transition detection
}

/**
 * @brief Update control mode based on RC switch position and connection status
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
static void Control_Mode_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info) 
{
    static uint8_t last_remote_value = 0x02;

    // Mode selection based on RC switch position
    if (remote_ctrl.rc.s[0] == 0x02) 
    {
        Control_Gimbal_Info->Type = GIMBAL_SLEEP;
    }
    else if (remote_ctrl.rc.s[0] == 0x03) 
    {
        Control_Gimbal_Info->Type = GIMBAL_REMOTE_UPPER;
    }
    else if (remote_ctrl.rc.s[0] == 0x01) 
    {
        Control_Gimbal_Info->Type = GIMBAL_REMOTE_IMU;
    }
		
		
    last_remote_value = remote_ctrl.rc.s[0];  // Record switch position

    // Execute the appropriate control function based on current mode

}

/**
 * @brief Update output values to be sent to motors
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
static void Control_Gimbal_Info_Update(Control_Gimbal_Info_Typedef *Control_Gimbal_Info) 
{
/*
	1		GIMBAL_REMOTE_IMU
	3		GIMBAL_REMOTE_JIXIE
	2   GIMBAL_SLEEP
	*/
	
	if((Control_Gimbal_Info->Type == GIMBAL_REMOTE_IMU)||(Control_Gimbal_Info->Type == GIMBAL_REMOTE_JIXIE)||(Control_Gimbal_Info->Type == GIMBAL_REMOTE_UPPER))
	{
	Control_Gimbal_Remote(Control_Gimbal_Info);
	}
		   
    // Set output values from PID controllers
//    Control_Gimbal_Info->SendValue_pitch =Pitch_Velocity_PID.Output;//(Pitch_Velocity_PID.Output); SMC_control_pitch.u
//		Control_Gimbal_Info->SendValue_pitch =SMC_control_pitch_alone.u;
    /* Keep the Pitch command at zero when leaving remote IMU mode. */
    Control_Gimbal_Info->SendValue_pitch = (Control_Gimbal_Info->Type == GIMBAL_REMOTE_IMU)
        ? (int16_t)lroundf(SMC_control_pitch_alone.u * PITCH_SMC_COUNTS_PER_NM) : 0;
	
	
  if(Control_Gimbal_Info->Type == GIMBAL_REMOTE_IMU){Control_Gimbal_Info->SendValue_yaw =SMC_control_yaw_alone.u;}//Yaw_Velocity_PID.Output ;//+ Yaw_Velocity_PID.Output;//(SMC_control_yaw.u);//(Yaw_Velocity_PID.Output);
	else if(Control_Gimbal_Info->Type == GIMBAL_REMOTE_UPPER)
	{    
		float SendValue_yaw= SMC_control_yaw_t.u+Yaw_CompSYM_PID.Output+0.17*Control_Gimbal_Info->Target.Yaw_Velocity-0.1*Control_Gimbal_Info->Measure.Yaw_IMU_Gyro;
    Control_Gimbal_Info->SendValue_yaw =SendValue_yaw;
	}
    
    // Zero outputs in sleep mode for safety
    if (Control_Gimbal_Info->Type == GIMBAL_SLEEP) 
    {
        Control_Gimbal_Info->SendValue_pitch = 0;
        Control_Gimbal_Info->SendValue_yaw= 0;
    }
}


static float Yaw_Wrap_Error(float error)
{
    while (error > PI) error -= 2.0f * PI;
    while (error < -PI) error += 2.0f * PI;
    return error;
}

void Yaw_Angle_Comp_Reset(void)
{
    uint16_t i;

    for (i = 0U; i < YAW_ERR_WINDOW_SIZE; i++) {
        yaw_error_buf[i] = 0.0f;
    }
    yaw_error_index = 0U;
    yaw_error_count = 0U;
    yaw_error_sum = 0.0f;
    yaw_error_sum_sq = 0.0f;
    yaw_pi_enter_count = 0U;
    yaw_pi_exit_count = 0U;
    yaw_pi_blend = 0.0f;
    yaw_pi_reset_pending = 0U;
    yaw_comp_state = YAW_COMP_SMC_ONLY;
    Yaw_CompSYM_PID.Output = 0.0f;
}

static void Yaw_Comp_State_Update(float target, float measure)
{
    float error = Yaw_Wrap_Error(target - measure);
    float variance = 0.0f;
    float mean;
    float old_error;
    uint8_t sine_candidate = 0U;
    uint8_t step_event = 0U;
    uint8_t steady = 0U;

    if (yaw_error_count == YAW_ERR_WINDOW_SIZE) {
        old_error = yaw_error_buf[yaw_error_index];
        yaw_error_sum -= old_error;
        yaw_error_sum_sq -= old_error * old_error;
    } else {
        yaw_error_count++;
    }

    yaw_error_buf[yaw_error_index] = error;
    yaw_error_sum += error;
    yaw_error_sum_sq += error * error;
    yaw_error_index++;
    if (yaw_error_index >= YAW_ERR_WINDOW_SIZE) {
        yaw_error_index = 0U;
    }

    if (yaw_error_count == YAW_ERR_WINDOW_SIZE) {
        mean = yaw_error_sum / (float)YAW_ERR_WINDOW_SIZE;
        variance = yaw_error_sum_sq / (float)YAW_ERR_WINDOW_SIZE - mean * mean;
        if (variance < 0.0f) variance = 0.0f;

        sine_candidate = (variance > YAW_PI_ON_VAR_MIN &&
                          variance < YAW_PI_ON_VAR_MAX);
        step_event = (variance > YAW_PI_OFF_VAR_HIGH);
        steady = (variance < YAW_PI_OFF_VAR_LOW);
    }

    if (yaw_comp_state == YAW_COMP_SMC_ONLY) {
        yaw_pi_exit_count = 0U;
        if (sine_candidate) {
            if (yaw_pi_enter_count < YAW_PI_ENTER_WINDOWS) {
                yaw_pi_enter_count++;
            }
            if (yaw_pi_enter_count >= YAW_PI_ENTER_WINDOWS) {
                yaw_comp_state = YAW_COMP_SMC_PI;
                yaw_pi_enter_count = 0U;
                yaw_pi_reset_pending = 0U;
                PID_Init(&Yaw_CompSYM_PID, PID_ANGLE, Yaw_CompSYM_PID_Param);
            }
        } else {
            yaw_pi_enter_count = 0U;
        }
    } else {
        yaw_pi_enter_count = 0U;
        if (step_event || steady) {
            if (step_event) {
                yaw_pi_exit_count = YAW_PI_EXIT_WINDOWS;
            } else if (yaw_pi_exit_count < YAW_PI_EXIT_WINDOWS) {
                yaw_pi_exit_count++;
            }
        } else {
            yaw_pi_exit_count = 0U;
        }
        if (yaw_pi_exit_count >= YAW_PI_EXIT_WINDOWS) {
            yaw_comp_state = YAW_COMP_SMC_ONLY;
            yaw_pi_exit_count = 0U;
            yaw_pi_reset_pending = 1U;
        }
    }

    if (yaw_comp_state == YAW_COMP_SMC_PI) {
        yaw_pi_blend += YAW_PI_BLEND_STEP;
        if (yaw_pi_blend > 1.0f) yaw_pi_blend = 1.0f;
    } else {
        yaw_pi_blend -= YAW_PI_BLEND_STEP;
        if (yaw_pi_blend < 0.0f) yaw_pi_blend = 0.0f;
        if (yaw_pi_reset_pending && yaw_pi_blend == 0.0f) {
            PID_Init(&Yaw_CompSYM_PID, PID_ANGLE, Yaw_CompSYM_PID_Param);
            yaw_pi_reset_pending = 0U;
        }
    }
}


/**
 * @brief Remote control mode implementation
 * @param Control_Gimbal_Info Pointer to gimbal control information structure
 * @retval None
 */
void Control_Gimbal_Remote(Control_Gimbal_Info_Typedef *Control_Gimbal_Info) 
{
if (Control_Gimbal_Info->Type == GIMBAL_REMOTE_UPPER) 
{
	// Lower yaw axis cascade control (motor encoder based)
			SMC_task(&SMC_control_pitch,Control_Gimbal_Info->Measure.Pitch_Motor_Angle, Control_Gimbal_Info->Measure.Pitch_Motor_Gyro);   
			PID_Calculate(&Pitch_Velocity_PID, SMC_control_pitch.u,
                  Control_Gimbal_Info->Measure.Pitch_Motor_Gyro);
			SMC_task_all(&SMC_control_yaw_t,
                     Control_Gimbal_Info->Measure.Yaw_IMU_Angle,
                     Control_Gimbal_Info->Measure.Yaw_IMU_Gyro,
                     Control_Gimbal_Info->Target.Yaw_Velocity,
                     Control_Gimbal_Info->Target.Yaw_Acceleration);
			
			Yaw_Comp_State_Update(Control_Gimbal_Info->Target.Yaw_Angle,
			                     Control_Gimbal_Info->Measure.Yaw_IMU_Angle);
			if (yaw_pi_blend > 0.0f) {
			PID_Calculate(&Yaw_CompSYM_PID,
				              Control_Gimbal_Info->Target.Yaw_Angle,
				              Control_Gimbal_Info->Measure.Yaw_IMU_Angle);
			Yaw_CompSYM_PID.Output *= yaw_pi_blend;
			} else {
			Yaw_CompSYM_PID.Output = 0.0f;
			}
	
	
}

	
if (Control_Gimbal_Info->Type == GIMBAL_REMOTE_IMU) 
{
//	  SMC_task(&SMC_control_pitch,Control_Gimbal_Info->Measure.Pitch_Motor_Angle, Control_Gimbal_Info->Measure.Pitch_Motor_Gyro);
//		PID_Calculate(&Pitch_Velocity_PID, SMC_control_pitch.u,
//                  Control_Gimbal_Info->Measure.Pitch_Motor_Gyro);
        SMC_task_yaw_hybrid(&SMC_control_pitch_alone,
                            SMC_control_pitch_alone.angle,
                            SMC_control_pitch_alone.ang_vel,
                            Control_Gimbal_Info->Target.Pitch_Velocity,
                            Control_Gimbal_Info->Target.Pitch_Acceleration);

        // Motor speed is relative to the rotating base. Use the head IMU for both feedback signals.
        SMC_control_yaw_alone.target = Control_Gimbal_Info->Target.Yaw_Angle;
        SMC_task_yaw_hybrid(&SMC_control_yaw_alone,
                            Control_Gimbal_Info->Measure.Yaw_IMU_Angle,
                            Control_Gimbal_Info->Measure.Yaw_IMU_Gyro,
                            Control_Gimbal_Info->Target.Yaw_Velocity,
                            Control_Gimbal_Info->Target.Yaw_Acceleration);
//	
		PID_Calculate(&Yaw_SYM_Velocity_PID, SMC_control_yaw.u ,Control_Gimbal_Info->Measure.Yaw_Motor_Gyro);
	
	
}
/*
if (Control_Gimbal_Info->Type == GIMBAL_REMOTE_JIXIE) 
{
//	
	SMC_task(&SMC_control_yaw,Control_Gimbal_Info->Measure.Yaw_Motor_Angle, Control_Gimbal_Info->Measure.Yaw_Motor_Gyro);   
//	
	PID_Calculate(&Yaw_SYM_Velocity_PID, SMC_control_yaw.u ,Control_Gimbal_Info->Measure.Yaw_Motor_Gyro);
	

}
*/
	
	
}
