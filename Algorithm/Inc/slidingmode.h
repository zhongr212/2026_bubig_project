#ifndef SLIDINGMODE_H
#define SLIDINGMODE_H


typedef struct
{
	float C1;
	float C2;
	float K;
	float target;
	float error_eps;
	float q;
	float p;
	float u_max;
	float J;
	float angle;
	float ang_vel;
	float epsilon;

	
	float err;
	float u;
	
	float error;
	float error_last;
	float target_dot;
	float target_ddot;
	float target_last;
	float error_all;


float s;
float ds;
	
	
}SMC;

extern void YawSMC(SMC* SMC_control,float c1,float c2,float k,float target,float error_eps,float q,float p,float u_max,float J,float epsilon );
extern void SMC_task_all(SMC* SMC_control,
                     float angle_now,
                     float angle_vel,
                     float target_vel,
                     float target_acc);
extern void SMC_task(SMC* SMC_control,float angle_now,float angle_vel);
extern void SMC_task_yaw_linear(SMC *control, float angle_now, float angle_vel,
                                float target_vel, float target_acc);
extern void SMC_task_yaw_hybrid(SMC *control, float angle_now, float angle_vel,
                                float target_vel, float target_acc);
extern SMC SMC_control_yaw;
extern SMC SMC_control_pitch;
extern SMC SMC_control_yaw_t;										 
extern SMC SMC_control_yaw_alone;
extern SMC SMC_control_pitch_alone;















#endif
