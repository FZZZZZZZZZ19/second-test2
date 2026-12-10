#ifndef YAW_CONTROL_H
#define YAW_CONTROL_H
#include "app_types.h"

typedef struct {
    float mean, m2, rate_radps, angle_rad;
    uint32_t stamp_ms;
    uint16_t count;
    bool ready;
} GyroEstimator;

bool gyro_estimator_step(GyroEstimator *s, float z, float norm, float accel,
                         bool stationary, uint32_t now);
/* Optional yaw-rate inner loop: command = target + Kp*(target - measured) + I, all rad/s. */
/* command = target + Kp*e + I + Kd*de/dt, e = target - measured. The derivative is filtered
 * (APP_YAW_D_TAU_S) and clamped; yaw_kd = 0 disables it. */
bool yaw_control_step(float *integral, const AppParam *p, float target, float measured,
                      float dt, bool planner_limited, float *command);
/* Forget the derivative history (call when the loop starts or the run is reset). */
void yaw_control_reset(void);
#endif
