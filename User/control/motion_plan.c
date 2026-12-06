/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "control_api.h"
#include <math.h>
#include <string.h>
bool motion_plan_step(MotionPlanState *s, const AppParam *p, float speed, float omega, float dt,
                      SideTargets *out) {
    if (!s || !p || !out)
        return false;
    memset(out, 0, sizeof(*out));
    float b = param_track(p);
    if (!isfinite(speed) || !isfinite(omega) || !isfinite(dt) || !isfinite(b) || b <= 0 ||
        dt <= 0 || dt > .05f || !isfinite(s->left) || !isfinite(s->right) || !isfinite(s->omega))
        return false;
    float target = app_clamp(speed, 0, APP_MAX_SPEED_MPS);
    float v = app_clamp(target, s->speed - p->decel_mps2 * dt, s->speed + p->accel_mps2 * dt);
    v = fmaxf(v, 0);
    /* The fast wheel may reach APP_TURN_OUTER_RATIO * max speed (or v if that is higher). Past 2v/b the slow
     * wheel would have to reverse; it stops at 0 instead and the fast wheel takes the whole difference: w*b. */
    float wlim = fmaxf(p->speed_max_mps * APP_TURN_OUTER_RATIO, v) / b;
    float w = app_clamp(omega, -wlim, wlim);
    w = app_clamp(w, s->omega - APP_YAW_SLEW_RADPS2 * dt, s->omega + APP_YAW_SLEW_RADPS2 * dt);
    w = app_clamp(w, -wlim, wlim);
    if (v < .0001f) {
        v = 0;
        w = 0;
    }
    float l = v - w * b * .5f, r = v + w * b * .5f;
    if (l < 0) { r -= l; l = 0; }
    if (r < 0) { l -= r; r = 0; }
    float peak = fmaxf(l, r),
          scale = peak > APP_MAX_SPEED_MPS ? APP_MAX_SPEED_MPS / peak : 1;
    l *= scale;
    r *= scale;
    s->left = fmaxf(0, l);
    s->right = fmaxf(0, r);
    s->omega = w;
    s->speed = v;
    out->left_mps = s->left;
    out->right_mps = s->right;
    out->model_v_mps = (s->left + s->right) * .5f;
    out->model_omega_radps = (s->right - s->left) / b;
    out->limited = fabsf(w - omega) > 1e-4f || scale < 1;
    return isfinite(s->left) && isfinite(s->right);
}
