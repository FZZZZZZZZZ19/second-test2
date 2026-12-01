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
/* Largest curvature the wheels can follow: the slow wheel keeps APP_INNER_RATIO of the common speed. */
float pursuit_curvature_limit(const AppParam *p);
#endif
