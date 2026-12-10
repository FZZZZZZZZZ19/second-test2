#ifndef PURSUIT_H
#define PURSUIT_H
#include "vision_control.h"
typedef struct {
    float curvature;   /* pure-pursuit curvature toward the aim point, 1/m, right positive */
    float speed_mps;   /* planned speed: corner grip and braking distance over the visible path */
    float aim_x, aim_z; /* aim point on the ground, metres (for the display and tests) */
} PursuitOutput;
/* Pure pursuit on a ground path (steering) plus a speed plan (see docs/V2.0纯跟踪与速度规划.md).
 * speed_now only moves the aim point: aim = base + gain * speed, capped by aim_max and the path end. */
bool pursuit_step(const VisionOutput *v, const AppParam *p, float speed_now, PursuitOutput *out);
/* Curvature of the circle that passes through the origin, tangent to +z, and the aim point. */
float pursuit_curvature(float aim_x, float aim_z);
/* Curvature ceiling (APP_KAPPA_MAX). The turn rate is limited by the fast wheel in motion_plan, not here. */
float pursuit_curvature_limit(const AppParam *p);
/* Speed used for omega = -speed * kappa. Equal to the planned speed on gentle arcs; on sharp ones (kappa from
 * APP_TURN_KAPPA_LO to HI) it blends up to turn_boost * max speed (menu: drive / turn boost), so a hard turn is not slow just
 * because the speed plan slowed the car for the corner: the slow wheel stops and the fast wheel jumps. */
float pursuit_turn_speed(const AppParam *p, float v, float curvature);

/* Frame-to-frame derivative of the aim curvature (the D part of a steering PD). One update per
 * fresh frame; `rate` is the low-passed d(kappa)/dt in 1/(m*s). A gap in the frames restarts it. */
typedef struct {
    float prev_k, rate;
    uint32_t prev_ms;
    bool valid;
} SteerRate;
void steer_rate_reset(SteerRate *s);
float steer_rate_update(SteerRate *s, float k, uint32_t capture_ms);

/* The aim point was computed from a frame captured earlier; the car has since turned by `rotated_rad`
 * (gyro, left positive). Re-aim at the same ground point from the current heading and return that
 * curvature (right positive), clamped to +-kmax. Unusable inputs return k unchanged. */
float pursuit_latency_curvature(float k, float aim_dist_m, float rotated_rad, float kmax);
#endif
