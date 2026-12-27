#include "slidingmode.h"
#include "math.h"
#include "arm_math.h"

SMC SMC_control_yaw;
SMC SMC_control_pitch;
SMC SMC_control_yaw_t;
SMC SMC_control_yaw_alone;
SMC SMC_control_pitch_alone;


static float Sign(float value)
{
    if (value > 0.0f) return 1.0f;
    if (value < 0.0f) return -1.0f;
    return 0.0f;
}

static float Sat(float value)
{
    if (fabsf(value) <= 1.0f) return value;
    return Sign(value);
}

static float Wrap_Angle(float angle)
{
    while (angle > PI) angle -= 2.0f * PI;
    while (angle < -PI) angle += 2.0f * PI;
    return angle;
}

void YawSMC(SMC *SMC_control,
            float c1,
            float c2,
            float k,
            float target,
            float error_eps,
            float q,
            float p,
            float u_max,
            float J,
            float epsilon)
{
    SMC_control->C1 = c1;
    SMC_control->C2 = c2;
    SMC_control->K = k;
    SMC_control->target = target;
    SMC_control->error_eps = error_eps;
    SMC_control->q = q;
    SMC_control->p = p;
    SMC_control->u_max = u_max;
    SMC_control->J = J;
    SMC_control->epsilon = epsilon;
    SMC_control->angle = 0.0f;
    SMC_control->ang_vel = 0.0f;
    SMC_control->u = 0.0f;
}

void SMC_task_all(SMC *SMC_control,
              float angle_now,
              float angle_vel,
              float target_vel,
              float target_acc)//lx的扩大输入代码
{
    float error;
    float error_dot;
    float error_power;
    float surface;
    float exponent;
    float output;

    SMC_control->angle = angle_now;
    SMC_control->ang_vel = angle_vel;

    error = Wrap_Angle(angle_now - SMC_control->target);
    error_dot = angle_vel - target_vel;
    exponent = SMC_control->q / SMC_control->p;

    if (fabsf(error) < SMC_control->error_eps) {
        SMC_control->u = 0.0f;
        return;
    }

    if (fabsf(error) < 0.1f) {
        surface = SMC_control->C1 * error + error_dot;
        output = SMC_control->J *
                 (target_acc
                  - SMC_control->C1 * error_dot
                  - SMC_control->C2 * error
                  - SMC_control->epsilon * Sat(surface)
                  - SMC_control->K * surface);
    } else {
        error_power = powf(fabsf(error), exponent);
        if (error < 0.0f) error_power = -error_power;

        surface = error_dot + SMC_control->C1 * error_power;
        output = SMC_control->J *
                 (target_acc
                  - SMC_control->epsilon * Sat(surface)
                  - SMC_control->K * surface
                  - SMC_control->C2 * error
                  - SMC_control->C1 * exponent * error_dot
                    * error_power / error);
    }

    if (output > SMC_control->u_max) output = SMC_control->u_max;
    if (output < -SMC_control->u_max) output = -SMC_control->u_max;
    SMC_control->u = output;
}

static const float SMC_YAW_TERMINAL_THRESHOLD_RAD = 0.017453292519943295f; /* 1 degree */

static void SMC_task_yaw_with_reference(SMC *control, float angle_now,
                                       float angle_vel, float target_vel,
                                       float target_acc, int use_terminal)//扩大输入代码的代码
{
    const float error_dot = angle_vel - target_vel;
    float surface_error;
    float surface_slope = 1.0f;
    float output;

    control->angle = angle_now;
    control->ang_vel = angle_vel;
    control->target_dot = target_vel;
    control->target_ddot = target_acc;
    control->target_last = control->target;
    control->error_last = control->error;
    control->err = angle_now - control->target;
    control->error = Wrap_Angle(control->err);
    surface_error = control->error;
    if (use_terminal && fabsf(control->error) >= SMC_YAW_TERMINAL_THRESHOLD_RAD)
    {
        const float exponent = control->q / control->p;
        // Apply the reference implementation's degree-based power in radians.
        const float scale = powf(fabsf(control->error) / SMC_YAW_TERMINAL_THRESHOLD_RAD,
                                 exponent - 1.0f);
        surface_error *= scale;
        surface_slope = exponent * scale;
    }

    control->s = error_dot + control->C1 * surface_error;
    control->ds = -control->K * control->s - control->epsilon * Sat(control->s);

    output = control->J * (target_acc - control->C1 * surface_slope * error_dot + control->ds);
    control->u = fmaxf(-control->u_max, fminf(control->u_max, output));
}

void SMC_task_yaw_linear(SMC *control, float angle_now, float angle_vel,
                         float target_vel, float target_acc)
{
    SMC_task_yaw_with_reference(control, angle_now, angle_vel, target_vel, target_acc, 0);
}

void SMC_task_yaw_hybrid(SMC *control, float angle_now, float angle_vel,
                         float target_vel, float target_acc)
{
    SMC_task_yaw_with_reference(control, angle_now, angle_vel, target_vel, target_acc, 1);
}

void err_tran(float* error)
{
  while (*error > PI) *error -= 2*PI;
  while (*error < -PI) *error += 2*PI;
}
float err_tt(float a,float b)
{
float erro = a-b;
	while (erro > PI) erro -= 2*PI;
  while (erro < -PI) erro += 2*PI;
	return erro;
}
void SMC_task(SMC* SMC_control,float angle_now,float angle_vel)//原开源文档代码
{
	
	SMC_control->angle = angle_now;
	SMC_control->ang_vel = angle_vel;
	float e_qp;
	float qp = SMC_control->q/SMC_control->p;

	
	
	SMC_control->error = SMC_control->angle - SMC_control->target;
	SMC_control->err = SMC_control->error;
	SMC_control->error_all += SMC_control->error;
	err_tran(&(SMC_control->error));
	float error_dot = SMC_control->ang_vel - SMC_control->target_dot;
	SMC_control->target_ddot = err_tt(SMC_control->target,SMC_control->target_last) - SMC_control->target_dot;//(SMC_control.target - target_last) - target_dot;
	SMC_control->target_dot = (SMC_control->target - SMC_control->target_last);
	err_tran(&SMC_control->target_dot);
	if (fabs(SMC_control->error) < SMC_control->error_eps)
	{
		SMC_control->u = 0;
		return;
	}

	if (SMC_control->error < 0)
		e_qp = -pow(fabs(SMC_control->error), qp);
	else
		e_qp = pow(fabs(SMC_control->error), qp);

	SMC_control->s = error_dot + SMC_control->C1 * e_qp + SMC_control->C2*SMC_control->error_all;
	SMC_control->ds = -SMC_control->epsilon * Sat(SMC_control->s) - SMC_control->K * SMC_control->s;
	SMC_control->u = SMC_control->J * (SMC_control->target_ddot + SMC_control->ds - SMC_control->C2 *SMC_control->error  - SMC_control->C1 * qp * error_dot * e_qp / (SMC_control->error) );

	if (fabs(SMC_control->error) < 0.0056)
	{
		SMC_control->error = SMC_control->angle  - SMC_control->target;
		err_tran(&SMC_control->error);
		SMC_control->s = SMC_control->C1 * SMC_control->error + error_dot + SMC_control->C2*SMC_control->error_all;//smc surface
		SMC_control->u = SMC_control->J * (SMC_control->target_ddot - SMC_control->C2 *SMC_control->error  - SMC_control->C1 * error_dot - SMC_control->epsilon * Sat(SMC_control->s) - SMC_control->K * SMC_control->s);
	}

	if (SMC_control->u > SMC_control->u_max)
		SMC_control->u = SMC_control->u_max;
	if (SMC_control->u < -SMC_control->u_max)
		SMC_control->u = -SMC_control->u_max;

	SMC_control->target_last = SMC_control->target;





}

