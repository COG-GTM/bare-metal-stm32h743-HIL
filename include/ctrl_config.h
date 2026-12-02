/*==============================================================================
 * Name        : ctrl_config.h
 * Description : Airspeed controller tuning and actuator limits, shared by the
 *               firmware (src/main.c) and the host build (host/pid_node.c).
===============================================================================*/
#ifndef CTRL_CONFIG_H
#define CTRL_CONFIG_H

#define CTRL_KP          500.0f   /* N / (m/s)     */
#define CTRL_KI           30.0f   /* N / m         */
#define CTRL_KD           10.0f   /* N / (m/s^2)   */
#define CTRL_DT            0.1f   /* sample period (s) */
#define CTRL_INIT_TAS     66.5f   /* m/s, Simulink initTAS */

/* Engine thrust range, same as the Saturation block in Simulink/uart.slx.
   An engine cannot push backwards. */
#define CTRL_THRUST_MIN_N     0.0f
#define CTRL_THRUST_MAX_N 10000.0f

#endif /* CTRL_CONFIG_H */
