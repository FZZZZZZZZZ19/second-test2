/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "pursuit.h"
#include "core_math.h"
#include <math.h>
#define SMOOTH_HALF 2u        /* 5-point moving average removes one-pixel jitter of the centreline */
#define CURVATURE_SPAN 3u     /* curvature from points +-3 samples (7.5 cm) apart */
/* Main loop only; kept out of the 2 KiB stack. */
static float sx[VISION_PATH_MAX], sz[VISION_PATH_MAX], ss[VISION_PATH_MAX];

float pursuit_curvature(float aim_x, float aim_z) {
    float d2 = aim_x * aim_x + aim_z * aim_z;
    return d2 > 1e-6f ? 2 * aim_x / d2 : 0;
}

float pursuit_turn_speed(const AppParam *p, float v, float curvature) {
    float s = app_clamp((fabsf(curvature) - APP_TURN_KAPPA_LO) / (APP_TURN_KAPPA_HI - APP_TURN_KAPPA_LO), 0, 1);
    float boost = p->turn_boost * p->speed_max_mps;
    return v + (fmaxf(boost, v) - v) * s;
}

float pursuit_curvature_limit(const AppParam *p) {
    (void)p;
    return APP_KAPPA_MAX;
}

/* Point at arc length `dist` along the smoothed path (ss/sx/sz already filled for n samples). */
static void point_at(unsigned n, float dist, float *x, float *z) {
    unsigned j = 1;
    while (j + 1 < n && ss[j] < dist)
        j++;
    float seg = ss[j] - ss[j - 1];
    float t = seg > 1e-6f ? app_clamp((dist - ss[j - 1]) / seg, 0, 1) : 1;
    *x = sx[j - 1] + (sx[j] - sx[j - 1]) * t;
    *z = sz[j - 1] + (sz[j] - sz[j - 1]) * t;
}

void steer_rate_reset(SteerRate *s) {
    *s = (SteerRate){0};
}

float steer_rate_update(SteerRate *s, float k, uint32_t capture_ms) {
    if (!isfinite(k)) {
        steer_rate_reset(s);
        return 0;
    }
    float rate = s->rate;
    if (s->valid) {
        uint32_t dt_ms = capture_ms - s->prev_ms;
        if (dt_ms == 0)
            return s->rate; /* the same frame again */
        if (dt_ms >= 5 && dt_ms <= APP_STEER_D_GAP_MS) {
            float dt = (float)dt_ms * .001f;
            rate += dt / (APP_STEER_D_TAU_S + dt) * ((k - s->prev_k) / dt - rate);
        } else
            rate = 0; /* frames were missing or out of order: no derivative across the gap */
    }
    s->prev_k = k;
    s->prev_ms = capture_ms;
    s->valid = true;
    s->rate = rate;
    return rate;
}

float pursuit_latency_curvature(float k, float aim_dist_m, float rotated_rad, float kmax) {
    if (!isfinite(k) || !isfinite(aim_dist_m) || !isfinite(rotated_rad) || !isfinite(kmax) ||
        aim_dist_m < .05f || fabsf(rotated_rad) > APP_LATENCY_MAX_ROT_RAD)
        return k;
    /* kappa = 2 sin(b) / d for an aim point at bearing b (right positive). A left turn of the car
     * by psi moves a fixed ground point to the right in the car frame: b' = b + psi. */
    float bearing = asinf(app_clamp(k * aim_dist_m * .5f, -1, 1));
    return app_clamp(2 * sinf(bearing + rotated_rad) / aim_dist_m, -kmax, kmax);
}

/* Unsigned curvature of the circle through three samples. */
static float circle_curvature(unsigned a, unsigned b, unsigned c) {
    float abx = sx[b] - sx[a], abz = sz[b] - sz[a];
    float bcx = sx[c] - sx[b], bcz = sz[c] - sz[b];
    float cax = sx[a] - sx[c], caz = sz[a] - sz[c];
    float denom = hypotf(abx, abz) * hypotf(bcx, bcz) * hypotf(cax, caz);
    if (denom < 1e-9f)
        return 0;
    return 2 * fabsf(abx * bcz - abz * bcx) / denom;
}

/* Speed that still lets the car brake to v_next over distance s: v^2 = v_next^2 + 2*a*s. */
static float braking_limit(float v_next, float decel, float s) {
    return sqrtf(v_next * v_next + 2 * decel * s);
}

/* Corner speed from the lateral grip budget; at or above v_max when the bend is gentle. */
static float corner_speed(float curvature, float lat_accel, float v_max) {
    if (curvature * v_max * v_max <= lat_accel)
        return v_max;
    return sqrtf(lat_accel / curvature);
}

bool pursuit_step(const VisionOutput *v, const AppParam *p, float speed_now, PursuitOutput *out) {
    if (!v || !p || !out || !v->valid || v->path_count < 3 || v->path_count > VISION_PATH_MAX ||
        !isfinite(speed_now))
        return false;
    const unsigned n = v->path_count;
    for (unsigned i = 0; i < n; i++)
        if (!isfinite(v->path_x[i]) || !isfinite(v->path_z[i]))
            return false;
    /* Smooth the interior; the first sample is the vehicle itself and the last is the path end. */
    sx[0] = v->path_x[0]; sz[0] = v->path_z[0];
    sx[n - 1] = v->path_x[n - 1]; sz[n - 1] = v->path_z[n - 1];
    for (unsigned i = 1; i + 1 < n; i++) {
        unsigned lo = i > SMOOTH_HALF ? i - SMOOTH_HALF : 0;
        unsigned hi = i + SMOOTH_HALF < n - 1 ? i + SMOOTH_HALF : n - 1;
        float ax = 0, az = 0;
        for (unsigned j = lo; j <= hi; j++) { ax += v->path_x[j]; az += v->path_z[j]; }
        sx[i] = ax / (float)(hi - lo + 1);
        sz[i] = az / (float)(hi - lo + 1);
    }
    ss[0] = 0;
    for (unsigned i = 1; i < n; i++)
        ss[i] = ss[i - 1] + hypotf(sx[i] - sx[i - 1], sz[i] - sz[i - 1]);
    const float total = ss[n - 1];
    if (total < 1e-3f)
        return false;

    /* Steering: aim at a fixed distance along the path (longer when faster), not at the nearest point. */
    float aim = p->aim_base_m + p->aim_gain_s * fmaxf(speed_now, 0);
    aim = app_clamp(aim, p->aim_base_m, p->aim_max_m);
    if (aim > total)
        aim = total;
    point_at(n, aim, &out->aim_x, &out->aim_z);
    float kmax = pursuit_curvature_limit(p);
    float k_far = app_clamp(pursuit_curvature(out->aim_x, out->aim_z), -kmax, kmax);
    /* Recentering: blend toward the curvature of a nearer aim point. On a steady arc both agree and
     * nothing changes; when the body is not lined up with the path the near point reacts first. */
    float k = k_far;
    float near_d = fminf(APP_RECENTER_AIM_M, aim);
    if (p->recenter_gain > 0 && near_d < aim) {
        float nx, nz;
        point_at(n, near_d, &nx, &nz);
        float k_near = app_clamp(pursuit_curvature(nx, nz), -kmax, kmax);
        k = k_far + p->recenter_gain * (k_near - k_far);
    }
    out->curvature = app_clamp(k, -kmax, kmax);

    /* Speed plan over the visible path: corner speed at every sample, limited by the distance
     * available to brake into it. The path end counts as a corner at the floor speed, so the car
     * never drives faster than it could stop within what it sees. */
    const float v_max = p->speed_max_mps, v_min = p->speed_min_mps;
    /* Brake lead: the car covers speed_now * lead before a target computed now takes effect. Only that much
     * less distance is left to brake in, so the plan starts slowing earlier by exactly the delay distance. */
    const float lead = fmaxf(p->brake_lead_s, 0) * fmaxf(speed_now, 0);
    float corner_plan = v_max;
    corner_plan = fminf(corner_plan, corner_speed(fabsf(out->curvature), p->lat_accel_mps2, v_max));
    float path_kappa_max = 0;
    for (unsigned i = CURVATURE_SPAN; i + CURVATURE_SPAN < n; i++) {
        float k = circle_curvature(i - CURVATURE_SPAN, i, i + CURVATURE_SPAN);
        if (k > path_kappa_max)
            path_kappa_max = k;
        float vc = corner_speed(k, p->lat_accel_mps2, v_max);
        corner_plan = fminf(corner_plan, braking_limit(vc, p->decel_mps2, fmaxf(ss[i] - lead, 0)));
    }
    /* Corner floor: only a right-angle corner -- the shape of the path itself (large three-point curvature),
     * not the vision element state -- may go below min speed. Everything else keeps the min-speed floor. */
    const bool right_angle = path_kappa_max >= APP_CORNER_KAPPA;
    const float corner_min = (right_angle && p->corner_min_mps > 0) ? fminf(p->corner_min_mps, v_min) : v_min;
    corner_plan = app_clamp(corner_plan, corner_min, v_max);
    float end_plan = braking_limit(v_min, p->decel_mps2, fmaxf(total - lead, 0));
    out->speed_mps = app_clamp(fminf(corner_plan, end_plan), corner_min, v_max);
    return isfinite(out->curvature) && isfinite(out->speed_mps);
}
