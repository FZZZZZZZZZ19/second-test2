#ifndef CONTROL_API_H
#define CONTROL_API_H
#include "core_math.h"
#include "vision_control.h"
bool speed_pi_step(SpeedPiState *s, float target, float measured, float dt, float kp, float ki,
                   float ff, float integral_limit, float duty_limit, float *out);
/* 带符号版本：target 可以是负的（内轮反转），输出占空比在 [-limit, limit]，负值表示反转。 */
bool speed_pi_step_signed(SpeedPiState *s, float target, float measured, float dt, float kp, float ki,
                          float ff, float integral_limit, float duty_limit, float *out);
/* Reverse-torque duty (0..brake_duty_max) while a wheel is much faster than its target; 0 otherwise. */
float speed_brake_duty(float target, float measured, float brake_duty_max);
/* speed and omega (left positive) become two wheel targets; common speed ramps with accel/decel.
 * inner_reverse = 0: the slow wheel never reverses (stops at 0 and the fast wheel carries w*b).
 * inner_reverse > 0: it may reverse up to -inner_reverse * fast wheel, the fast wheel stays at its
 * geometric value. Capped by max speed. The turn rate also has a shock limit. */
bool motion_plan_step(MotionPlanState *s, const AppParam *p, float speed, float omega, float dt,
                      SideTargets *out);
#endif
