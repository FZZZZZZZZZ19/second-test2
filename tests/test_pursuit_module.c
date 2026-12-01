#include "pursuit.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Path of n samples, VISION_PATH_STEP_M apart: straight for `straight` metres, then a circle of
 * radius r turning right (dir=+1) or left (dir=-1). r=0 keeps it straight. */
static void make_path(VisionOutput *v, unsigned n, float straight, float r, int dir) {
    memset(v, 0, sizeof *v);
    for (unsigned i = 0; i < n; i++) {
        float s = (float)i * VISION_PATH_STEP_M;
        if (r <= 0 || s <= straight) {
            v->path_x[i] = 0;
            v->path_z[i] = s;
        } else {
            float th = (s - straight) / r;
            v->path_x[i] = (float)dir * r * (1 - cosf(th));
            v->path_z[i] = straight + r * sinf(th);
        }
    }
    v->path_count = (uint8_t)n;
    v->valid = true;
}

int main(void) {
    AppParam p;
    param_defaults(&p);
    VisionOutput v;
    PursuitOutput o;

    /* The curvature formula: a point straight ahead is 0; (x,z)=(r(1-cos),r sin) gives 1/r. */
    assert(pursuit_curvature(0, .5f) == 0);
    assert(fabsf(pursuit_curvature(.1f, .5f) - 2 * .1f / (.01f + .25f)) < 1e-6f);
    assert(pursuit_curvature(-.1f, .5f) < 0);
    assert(pursuit_curvature(0, 0) == 0);
    assert(fabsf(pursuit_curvature_limit(&p) - 2 * (1 - APP_INNER_RATIO) / .1666f) < 1e-3f);

    /* Straight path: no steering, full speed, the aim point sits base + gain*speed ahead. */
    make_path(&v, 40, 0, 0, 1);
    assert(pursuit_step(&v, &p, 0, &o));
    assert(fabsf(o.curvature) < 1e-6f && fabsf(o.speed_mps - p.speed_max_mps) < 1e-6f);
    assert(fabsf(o.aim_z - p.aim_base_m) < 1e-3f && fabsf(o.aim_x) < 1e-6f);
    assert(pursuit_step(&v, &p, 1.0f, &o));
    assert(fabsf(o.aim_z - (p.aim_base_m + p.aim_gain_s)) < 1e-3f);
    assert(pursuit_step(&v, &p, 10.0f, &o)); /* capped by aim_max */
    assert(fabsf(o.aim_z - p.aim_max_m) < 1e-3f);
    assert(pursuit_step(&v, &p, -1.0f, &o) && fabsf(o.aim_z - p.aim_base_m) < 1e-3f); /* reverse never shrinks it */

    /* Right and left circles of radius .25 m: curvature +-4, right positive, speed from the grip budget. */
    make_path(&v, 40, 0, .25f, 1);
    assert(pursuit_step(&v, &p, 0, &o));
    assert(o.curvature > 0 && fabsf(o.curvature - 4) < .4f);
    float vc = sqrtf(p.lat_accel_mps2 / 4);
    assert(o.speed_mps >= vc - .05f && o.speed_mps <= vc + .08f);
    make_path(&v, 40, 0, .25f, -1);
    assert(pursuit_step(&v, &p, 0, &o));
    assert(o.curvature < 0 && fabsf(o.curvature + 4) < .4f);

    /* A gentle bend does not slow the car: kappa*v_max^2 stays under the lateral budget. */
    make_path(&v, 40, 0, 2.0f, 1);
    assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.speed_mps - p.speed_max_mps) < 1e-6f);

    /* A bend ahead slows the car before it gets there; the floor speed is kept. */
    p.decel_mps2 = .5f;
    p.lat_accel_mps2 = 1.0f;
    make_path(&v, 40, 0, 0, 1);
    assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.speed_mps - p.speed_max_mps) < 1e-6f);
    make_path(&v, 40, .5f, .15f, 1);
    assert(pursuit_step(&v, &p, 0, &o));
    assert(o.speed_mps < p.speed_max_mps - .05f && o.speed_mps >= p.speed_min_mps - 1e-6f);
    /* A short visible path: the car must be able to stop within it. */
    make_path(&v, 8, 0, 0, 1);
    assert(pursuit_step(&v, &p, 0, &o));
    float end_limit = sqrtf(p.speed_min_mps * p.speed_min_mps + 2 * p.decel_mps2 * 7 * VISION_PATH_STEP_M);
    assert(fabsf(o.speed_mps - end_limit) < 1e-3f);
    param_defaults(&p);

    /* The curvature is clamped to what the wheels can follow. */
    make_path(&v, 40, 0, 0, 1);
    for (unsigned i = 1; i < 40; i++) { v.path_x[i] = .05f * (float)i; v.path_z[i] = .001f * (float)i; }
    assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature) <= pursuit_curvature_limit(&p) + 1e-4f);

    /* Refusals. */
    make_path(&v, 2, 0, 0, 1);
    assert(!pursuit_step(&v, &p, 0, &o));
    make_path(&v, 40, 0, 0, 1);
    v.valid = false;
    assert(!pursuit_step(&v, &p, 0, &o));
    v.valid = true; v.path_x[10] = NAN;
    assert(!pursuit_step(&v, &p, 0, &o));
    v.path_x[10] = 0;
    assert(!pursuit_step(&v, &p, NAN, &o));
    v.path_count = VISION_PATH_MAX + 1;
    assert(!pursuit_step(&v, &p, 0, &o));
    assert(!pursuit_step(NULL, &p, 0, &o) && !pursuit_step(&v, NULL, 0, &o) && !pursuit_step(&v, &p, 0, NULL));
    puts("PASS: pure-pursuit curvature sign/magnitude, aim distance, corner/braking speed plan, refusals");
    return 0;
}
