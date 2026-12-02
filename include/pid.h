/*==============================================================================
 * Name        : pid.h
 * Description : Discrete PID control law (hardware independent).
 *
 *   v_k = k_p e_k + k_i * I_k + k_d (y_{k-1} - y_k) / d
 *   u_k = clamp(v_k, u_min, u_max)
 *
 * Anti-windup (conditional integration): I_k = I_{k-1} + e_k d, except when
 * the output is saturated and e_k would drive it further into saturation; then
 * the integral is held. Without this the integrator keeps accumulating error
 * the actuator cannot act on (e.g. negative thrust) and the loop overshoots.
 *
 * This unit contains no HAL / register access so the exact same source is
 * compiled for the Cortex-M7 target and for the host (software HIL, unit tests).
===============================================================================*/
#ifndef PID_H
#define PID_H

typedef struct {
  float k_p;
  float k_i;
  float k_d;
  float d;         /* sample period (s) */
  float sum_err;   /* integral state */
  float old_meas;  /* previous measurement, for derivative on measurement */
  float u_min;     /* actuator limits (default: unlimited) */
  float u_max;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *pid, float k_p, float k_i, float k_d, float d, float init_meas);
void  pid_set_limits(pid_ctrl_t *pid, float u_min, float u_max);
float pid_step(pid_ctrl_t *pid, float ref, float meas);

#endif /* PID_H */
