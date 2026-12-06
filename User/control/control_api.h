#ifndef CONTROL_API_H
#define CONTROL_API_H
#include "core_math.h"
#include "vision_control.h"
bool speed_pi_step(SpeedPiState *s, float target, float measured, float dt, float kp, float ki,
                   float ff, float integral_limit, float duty_limit, float *out);
/* Reverse-torque duty (0..brake_duty_max) while a wheel is much faster than its target; 0 otherwise. */
float speed_brake_duty(float target, float measured, float brake_duty_max);
/* speed and omega (left positive) become two wheel targets; common speed ramps with accel/decel.
 * The slow wheel never reverses: when w*b/2 exceeds v it stops at 0 and the fast wheel carries w*b,
 * capped by max speed. The turn rate also has a shock limit (pure pursuit is already smooth). */
bool motion_plan_step(MotionPlanState *s, const AppParam *p, float speed, float omega, float dt,
                      SideTargets *out);
#endif
