/* Host unit tests for src/pid.c (no HAL). Build: make test */
#include "pid.h"
#include <math.h>
#include <stdio.h>

static int fails = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)
#define NEAR(a, b, tol) (fabsf((a) - (b)) < (tol))

int main(void)
{
  pid_ctrl_t pid;

  /* Proportional only: u = kp * e */
  pid_init(&pid, 2.0f, 0.0f, 0.0f, 0.1f, 10.0f);
  CHECK(NEAR(pid_step(&pid, 15.0f, 10.0f), 10.0f, 1e-5f), "P term: 2*(15-10) = 10");

  /* Integral accumulates e*d each step */
  pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  pid_step(&pid, 1.0f, 0.0f);
  CHECK(NEAR(pid_step(&pid, 1.0f, 0.0f), 0.2f, 1e-5f), "I term: two steps of e=1, d=0.1 -> 0.2");

  /* Derivative on measurement: (old - new)/d, first step uses init_meas */
  pid_init(&pid, 0.0f, 0.0f, 1.0f, 0.1f, 66.5f);
  CHECK(NEAR(pid_step(&pid, 0.0f, 67.5f), -10.0f, 1e-4f), "D term: (66.5-67.5)/0.1 = -10");
  CHECK(NEAR(pid_step(&pid, 0.0f, 67.5f), 0.0f, 1e-5f), "D term: no change -> 0");

  /* Firmware gains, first sample: matches the original inline main.c arithmetic */
  pid_init(&pid, 500.0f, 30.0f, 10.0f, 0.1f, 66.5f);
  float u = pid_step(&pid, 80.0f, 66.5f);
  /* err=13.5, sum=1.35, diff=0 -> 500*13.5 + 30*1.35 = 6790.5 */
  CHECK(NEAR(u, 6790.5f, 1e-2f), "firmware gains first step = 6790.5 N");

  /* Zero error, steady state: output equals integral memory only */
  pid_init(&pid, 500.0f, 30.0f, 10.0f, 0.1f, 80.0f);
  CHECK(NEAR(pid_step(&pid, 80.0f, 80.0f), 0.0f, 1e-5f), "zero error, zero history -> 0");

  /* --- Output saturation + anti-windup ---------------------------------- */

  /* Default limits are unbounded: identical to the unsaturated law above */
  pid_init(&pid, 500.0f, 30.0f, 10.0f, 0.1f, 66.5f);
  CHECK(NEAR(pid_step(&pid, 80.0f, 66.5f), 6790.5f, 1e-2f), "no limits set -> unchanged output");

  /* Output is clamped to [u_min, u_max] */
  pid_init(&pid, 2.0f, 0.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, 0.0f, 5.0f);
  CHECK(NEAR(pid_step(&pid, 10.0f, 0.0f), 5.0f, 1e-6f), "clamped at u_max (2*10=20 -> 5)");
  CHECK(NEAR(pid_step(&pid, -10.0f, 0.0f), 0.0f, 1e-6f), "clamped at u_min (2*-10=-20 -> 0): no negative thrust");

  /* Integral is held while saturated in the direction of the error */
  pid_init(&pid, 1.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, 0.0f, 100.0f);
  for (int i = 0; i < 50; i++) pid_step(&pid, -10.0f, 0.0f);     /* wants -10 - ..., clamped at 0 */
  CHECK(NEAR(pid.sum_err, 0.0f, 1e-6f), "50 steps saturated low: integral not wound down");

  /* Same history without limits winds the integral (the bug being fixed) */
  pid_init(&pid, 1.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  for (int i = 0; i < 50; i++) pid_step(&pid, -10.0f, 0.0f);
  CHECK(NEAR(pid.sum_err, -50.0f, 1e-3f), "reference: unlimited PID winds integral to -50");

  /* Saturated high with error still pushing up: integral held */
  pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, 0.0f, 1.0f);
  pid.sum_err = 5.0f;
  float u_hi = pid_step(&pid, 1.0f, 0.0f);
  CHECK(NEAR(u_hi, 1.0f, 1e-6f) && NEAR(pid.sum_err, 5.0f, 1e-6f), "saturated high, err>0: integral held (5)");

  /* Integral still integrates when the error pulls the output out of saturation */
  pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, 0.0f, 1.0f);
  pid.sum_err = 5.0f;                                           /* u = 5 -> saturated high */
  float u_sat = pid_step(&pid, -1.0f, 0.0f);                    /* err < 0 drives it back  */
  CHECK(NEAR(u_sat, 1.0f, 1e-6f) && NEAR(pid.sum_err, 4.9f, 1e-5f), "saturated high, err<0: integral unwinds (5 -> 4.9)");

  /* Inside the limits the integral behaves exactly as before */
  pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, -100.0f, 100.0f);
  pid_step(&pid, 1.0f, 0.0f);
  CHECK(NEAR(pid_step(&pid, 1.0f, 0.0f), 0.2f, 1e-5f), "within limits: I term unchanged (0.2)");

  /* Recovery from saturation is immediate: no wound-up integral to burn off */
  pid_init(&pid, 500.0f, 30.0f, 0.0f, 0.1f, 0.0f);
  pid_set_limits(&pid, 0.0f, 10000.0f);
  pid.sum_err = 100.0f;                                         /* trimmed: I = 3000 N */
  for (int i = 0; i < 100; i++) pid_step(&pid, 0.0f, 15.0f);    /* 10 s overspeed, cmd clamped at 0 */
  CHECK(NEAR(pid.sum_err, 100.0f, 1e-3f), "10 s overspeed: trim integral preserved");
  CHECK(NEAR(pid_step(&pid, 0.0f, 0.0f), 3000.0f, 1e-1f), "back on setpoint: trim thrust 3000 N immediately");

  printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
  return fails ? 1 : 0;
}
