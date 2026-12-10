/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "yaw_control.h"
#include "core_math.h"
#include <math.h>

bool gyro_estimator_step(GyroEstimator *s, float z, float norm, float accel,
                         bool stationary, uint32_t now) {
    if (!isfinite(z) || !isfinite(norm) || !isfinite(accel))
        return false;
    uint32_t elapsed = now - s->stamp_ms;
    if (s->ready) {
        float rate = z - s->mean;
        if (elapsed <= APP_GYRO_TIMEOUT_MS)
            s->angle_rad += .0005f * (float)elapsed * (s->rate_radps + rate);
        s->rate_radps = rate;
        s->stamp_ms = now;
        return isfinite(s->rate_radps) && isfinite(s->angle_rad);
    }
    if (!stationary || norm > .08f || fabsf(accel - 1) > .1f) {
        *s = (GyroEstimator){0};
        return true;
    }
    if (s->count && elapsed > APP_GYRO_TIMEOUT_MS)
        *s = (GyroEstimator){0};
    s->stamp_ms = now;
    s->count++;
    float delta = z - s->mean;
    s->mean += delta / s->count;
    s->m2 += delta * (z - s->mean);
    if (s->count == APP_GYRO_CAL_SAMPLES) {
        if (s->m2 / (s->count - 1) <= .0001f)
            s->ready = true;
        else
            *s = (GyroEstimator){0};
    }
    return true;
}

static float previous_error, error_rate;
static bool error_rate_valid;
void yaw_control_reset(void) {
    previous_error = error_rate = 0;
    error_rate_valid = false;
}
bool yaw_control_step(float *integral, const AppParam *p, float target, float measured,
                      float dt, bool planner_limited, float *command) {
    if (!isfinite(target) || !isfinite(measured) || !isfinite(dt) || dt <= 0 || dt > .05f ||
        !isfinite(*integral) || !isfinite(p->yaw_kp) || !isfinite(p->yaw_ki) || !isfinite(p->yaw_kd) ||
        p->yaw_kp < 0 || p->yaw_kp > APP_YAW_GAIN_MAX ||
        p->yaw_ki < 0 || p->yaw_ki > APP_YAW_GAIN_MAX ||
        p->yaw_kd < 0 || p->yaw_kd > APP_YAW_KD_MAX)
        return false;
    float error = target - measured;
    float inc = p->yaw_ki * error * dt;
    float proportional = p->yaw_kp * error;
    /* D on the error: lead when the target moves, damping when the measured rate moves. The raw
     * derivative is clamped (a stale gyro sample arrives as a jump) and then low-passed. */
    float derivative = 0;
    if (error_rate_valid && p->yaw_kd > 0) {
        float raw = app_clamp((error - previous_error) / dt, -APP_YAW_D_MAX_RADPS2, APP_YAW_D_MAX_RADPS2);
        error_rate += dt / (APP_YAW_D_TAU_S + dt) * (raw - error_rate);
        derivative = p->yaw_kd * error_rate;
    }
    previous_error = error;
    error_rate_valid = true;
    float candidate = app_clamp(*integral + inc, -APP_YAW_INTEGRAL_MAX_RADPS, APP_YAW_INTEGRAL_MAX_RADPS);
    float correction = proportional + candidate + derivative;
    if (!isfinite(correction) || !isfinite(inc))
        return false;
    bool unwinding = fabsf(candidate) < fabsf(*integral);
    if ((!planner_limited || unwinding) &&
        !((correction > APP_YAW_CORR_MAX_RADPS && inc > 0) || (correction < -APP_YAW_CORR_MAX_RADPS && inc < 0)))
        *integral = candidate;
    *command = target + app_clamp(proportional + *integral + derivative, -APP_YAW_CORR_MAX_RADPS,
                                  APP_YAW_CORR_MAX_RADPS);
    return isfinite(*command);
}
