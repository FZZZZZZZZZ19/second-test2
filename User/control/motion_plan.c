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
    /* 内轮反转：老行为是内轮到 0 就把差值加到外轮上（外轮被推到很高、容易漂、转角偏大）。
     * inner_reverse > 0 时允许内轮反向到 -inner_reverse * 外轮，外轮保持几何解不再加码；
     * 0 保持老行为。 */
    float rev = p->inner_reverse;
    if (l < 0 && r > 0) {
        if (rev <= 0) { r -= l; l = 0; }
        else {
            float floor_l = -rev * r;
            if (l < floor_l) l = floor_l;
        }
    }
    if (r < 0 && l > 0) {
        if (rev <= 0) { l -= r; r = 0; }
        else {
            float floor_r = -rev * l;
            if (r < floor_r) r = floor_r;
        }
    }
    /* 外轮速度抑制：外轮目标不超过 outer_max * speed_max_mps（直行时至少保持 v，不受影响）。
     * 超限时削掉外轮，再按同样的目标转角速率把内轮往下压；内轮压到反转下限为止，
     * 压不动时实际转角速率由外轮上限决定。 */
    bool outer_capped = false;
    float outer_cap = fmaxf(v, p->outer_max * p->speed_max_mps);
    if (w > 0 && r > outer_cap) {
        r = outer_cap;
        l = r - w * b;
        outer_capped = true;
    } else if (w < 0 && l > outer_cap) {
        l = outer_cap;
        r = l + w * b;
        outer_capped = true;
    }
    if (outer_capped) {
        if (l < 0 && r > 0) {
            float floor_l = rev > 0 ? -rev * r : 0;
            if (l < floor_l) l = floor_l;
        }
        if (r < 0 && l > 0) {
            float floor_r = rev > 0 ? -rev * l : 0;
            if (r < floor_r) r = floor_r;
        }
    }
    float peak = fmaxf(fabsf(l), fabsf(r)),
          scale = peak > APP_MAX_SPEED_MPS ? APP_MAX_SPEED_MPS / peak : 1;
    l *= scale;
    r *= scale;
    s->left = l;
    s->right = r;
    s->omega = w;
    s->speed = v;
    out->left_mps = s->left;
    out->right_mps = s->right;
    out->model_v_mps = (s->left + s->right) * .5f;
    out->model_omega_radps = (s->right - s->left) / b;
    out->limited = fabsf(w - omega) > 1e-4f || scale < 1 || outer_capped;
    return isfinite(s->left) && isfinite(s->right);
}
