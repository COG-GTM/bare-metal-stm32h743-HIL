/*==============================================================================
 * Name        : pid.c
 * Description : Discrete PID control law (hardware independent).
===============================================================================*/
#include "pid.h"
#include <float.h>

void pid_init(pid_ctrl_t *pid, float k_p, float k_i, float k_d, float d, float init_meas)
{
  pid->k_p = k_p;
  pid->k_i = k_i;
  pid->k_d = k_d;
  pid->d = d;
  pid->sum_err = 0.0f;
  pid->old_meas = init_meas;
  pid->u_min = -FLT_MAX;
  pid->u_max = FLT_MAX;
}

void pid_set_limits(pid_ctrl_t *pid, float u_min, float u_max)
{
  pid->u_min = u_min;
  pid->u_max = u_max;
}

float pid_step(pid_ctrl_t *pid, float ref, float meas)
{
  float err      = ref - meas;                       /* proportional action */
  float diff_err = (pid->old_meas - meas) / pid->d;  /* derivative action   */
  float sum_err  = pid->sum_err + err * pid->d;      /* integral action     */
  pid->old_meas  = meas;

  float u = pid->k_p * err + pid->k_i * sum_err + pid->k_d * diff_err;

  /* Anti-windup: only commit the integral if it does not push further into saturation. */
  if ((u > pid->u_max && err > 0.0f) || (u < pid->u_min && err < 0.0f)) {
    u = pid->k_p * err + pid->k_i * pid->sum_err + pid->k_d * diff_err;
  } else {
    pid->sum_err = sum_err;
  }

  if (u > pid->u_max) u = pid->u_max;
  if (u < pid->u_min) u = pid->u_min;
  return u;
}
