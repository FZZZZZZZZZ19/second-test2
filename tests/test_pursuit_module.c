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
    assert(pursuit_curvature_limit(&p) == APP_KAPPA_MAX);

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

    /* Corner floor: only a right-angle corner (vision element 6) may go below min speed. */
    param_defaults(&p);
    p.speed_max_mps = 7.0f; p.speed_min_mps = 6.0f; p.decel_mps2 = 20.0f; p.lat_accel_mps2 = 3.0f;
    p.brake_lead_s = 0; p.corner_min_mps = 4.5f;
    make_path(&v, 40, 0, .15f, 1);       /* r=.15: corner_speed = sqrt(3/6.67) = .67, below min */
    v.element_debug = (VisionElementDebug){0, 0, true};                 /* ordinary bend: old floor, min speed */
    assert(pursuit_step(&v, &p, 6.5f, &o) && fabsf(o.speed_mps - 6.0f) < 1e-3f);
    v.element_debug = (VisionElementDebug){APP_CORNER_ELEMENT, 0, true}; /* element 6: corner floor applies */
    assert(pursuit_step(&v, &p, 6.5f, &o) && fabsf(o.speed_mps - 4.5f) < 1e-3f);
    v.element_debug = (VisionElementDebug){0, 0, false};                 /* no element info: old floor */
    assert(pursuit_step(&v, &p, 6.5f, &o) && fabsf(o.speed_mps - 6.0f) < 1e-3f);
    make_path(&v, 40, 0, 0, 1);          /* straight, even with element 6: cruise stays at max speed */
    v.element_debug = (VisionElementDebug){APP_CORNER_ELEMENT, 0, true};
    assert(pursuit_step(&v, &p, 6.5f, &o) && fabsf(o.speed_mps - 7.0f) < 1e-3f);
    p.corner_min_mps = 8.0f;             /* never above min speed */
    make_path(&v, 40, 0, .15f, 1);
    assert(pursuit_step(&v, &p, 6.5f, &o) && fabsf(o.speed_mps - 6.0f) < 1e-3f);
    param_defaults(&p);

    /* Brake lead: the delay distance (speed * lead) is subtracted from the braking distance. */
    param_defaults(&p);
    p.speed_max_mps = 5.0f; p.speed_min_mps = .4f; p.decel_mps2 = 3.0f; p.brake_lead_s = 0;
    make_path(&v, 40, 0, 0, 1);          /* 0.975 m of straight path, end treated as min-speed corner */
    assert(pursuit_step(&v, &p, 5.0f, &o));
    float no_lead = o.speed_mps;
    assert(fabsf(no_lead - sqrtf(.4f * .4f + 2 * 3 * .975f)) < .02f);
    p.brake_lead_s = 0.2f;               /* 5 * 0.2 = 1.0 m > the visible path: already at the floor */
    assert(pursuit_step(&v, &p, 5.0f, &o) && fabsf(o.speed_mps - p.speed_min_mps) < 1e-4f);
    p.brake_lead_s = 0.1f;               /* 0.5 m lost to the delay: slower than without the lead */
    assert(pursuit_step(&v, &p, 5.0f, &o) && o.speed_mps < no_lead - .1f && o.speed_mps > p.speed_min_mps);
    /* No lead at standstill: 0 * lead adds nothing. */
    p.brake_lead_s = 0.2f;
    assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.speed_mps - no_lead) < .02f);
    param_defaults(&p);

    /* The curvature is clamped to what the wheels can follow. */
    make_path(&v, 40, 0, 0, 1);
    for (unsigned i = 1; i < 40; i++) { v.path_x[i] = .05f * (float)i; v.path_z[i] = .001f * (float)i; }
    assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature) <= pursuit_curvature_limit(&p) + 1e-4f);

    /* Recentering: the curvature moves from the far-aim value toward the 0.2 m near-aim value. A body
     * angled by 0.1 rad to a straight path sees 2 sin(th)/d at distance d. */
    {
        const float th = .1f;
        make_path(&v, 40, 0, 0, 1);
        for (unsigned i = 0; i < 40; i++) {
            float s = (float)i * VISION_PATH_STEP_M;
            v.path_x[i] = s * sinf(th);
            v.path_z[i] = s * cosf(th);
        }
        float far_k = 2 * sinf(th) / p.aim_base_m, near_k = 2 * sinf(th) / APP_RECENTER_AIM_M;
        p.recenter_gain = 0;
        assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature - far_k) < 2e-3f);
        p.recenter_gain = 1;
        assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature - near_k) < 2e-3f);
        p.recenter_gain = .25f;
        assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature - (far_k + .25f * (near_k - far_k))) < 2e-3f);
        /* On a steady arc the near and far aim agree: the gain changes nothing. */
        make_path(&v, 40, 0, .5f, 1);
        p.recenter_gain = 0;
        assert(pursuit_step(&v, &p, 0, &o));
        float arc0 = o.curvature;
        p.recenter_gain = .5f;
        assert(pursuit_step(&v, &p, 0, &o) && fabsf(o.curvature - arc0) < .05f);
        param_defaults(&p);
    }

    /* Steering derivative: the filtered frame-to-frame change of the aim curvature. */
    {
        SteerRate sr;
        steer_rate_reset(&sr);
        assert(steer_rate_update(&sr, 0, 1000) == 0);
        float a = .02f / (APP_STEER_D_TAU_S + .02f);
        float r1 = steer_rate_update(&sr, 1.0f, 1020);            /* a jump of 1 in 20 ms */
        assert(fabsf(r1 - a * 50.0f) < 1e-3f);
        assert(steer_rate_update(&sr, 1.0f, 1020) == r1);         /* the same frame again: unchanged */
        float r2 = steer_rate_update(&sr, 1.0f, 1040);            /* constant: decays toward 0 */
        assert(r2 > 0 && r2 < r1);
        assert(steer_rate_update(&sr, 5.0f, 1040 + APP_STEER_D_GAP_MS + 20) == 0); /* gap: restart */
        assert(steer_rate_update(&sr, NAN, 2000) == 0 && !sr.valid);
    }

    /* Gyro latency compensation: re-aim the same ground point after the car turned left by psi. */
    {
        const float kmax = 10.0f;
        assert(fabsf(pursuit_latency_curvature(0, .5f, 0, kmax)) < 1e-6f);
        assert(fabsf(pursuit_latency_curvature(0, .5f, .1f, kmax) - 2 * sinf(.1f) / .5f) < 1e-5f); /* left turn -> right */
        assert(fabsf(pursuit_latency_curvature(0, .5f, -.1f, kmax) + 2 * sinf(.1f) / .5f) < 1e-5f);
        /* A point at bearing 30 degrees (k = 2 sin(30)/.5 = 2) is dead ahead after turning 30 degrees right. */
        assert(fabsf(pursuit_latency_curvature(2.0f, .5f, -.5235988f, kmax)) < 1e-4f);
        assert(pursuit_latency_curvature(0, .1f, .9f, 3.0f) == 3.0f);                  /* clamped to kmax */
        assert(pursuit_latency_curvature(1.5f, .02f, .1f, kmax) == 1.5f);              /* aim too close */
        assert(pursuit_latency_curvature(1.5f, .5f, 1.5f, kmax) == 1.5f);              /* rotation too large */
        assert(isnan(pursuit_latency_curvature(NAN, .5f, .1f, kmax)));
    }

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
    /* Turning speed: the planned speed on gentle arcs, boosted toward 0.6 x max speed on sharp ones. */
    param_defaults(&p);
    assert(pursuit_turn_speed(&p, .4f, 0) == .4f && pursuit_turn_speed(&p, .4f, -APP_TURN_KAPPA_LO) == .4f);
    assert(fabsf(pursuit_turn_speed(&p, .4f, APP_TURN_KAPPA_HI) - p.turn_boost * p.speed_max_mps) < 1e-6f);
    assert(pursuit_turn_speed(&p, .4f, -20) == pursuit_turn_speed(&p, .4f, 20));
    float mid = pursuit_turn_speed(&p, .4f, .5f * (APP_TURN_KAPPA_LO + APP_TURN_KAPPA_HI));
    assert(mid > .4f && mid < p.turn_boost * p.speed_max_mps);
    assert(pursuit_turn_speed(&p, 2.0f, 20) == 2.0f); /* never below the planned speed */
    /* turn_boost is a parameter: it scales the boosted turning speed, 0 switches the boost off. */
    p.turn_boost = .3f;                                   /* 0.3 x max speed 1.0 = 0.3 m/s, above a planned 0.1 */
    assert(fabsf(pursuit_turn_speed(&p, .1f, APP_TURN_KAPPA_HI) - .3f * p.speed_max_mps) < 1e-6f);
    assert(pursuit_turn_speed(&p, .4f, APP_TURN_KAPPA_HI) == .4f);
    p.turn_boost = 0;
    assert(pursuit_turn_speed(&p, .1f, APP_TURN_KAPPA_HI) == .1f && pursuit_turn_speed(&p, .1f, 20) == .1f);
    param_defaults(&p);
    puts("PASS: pure-pursuit curvature sign/magnitude, aim distance, corner/braking speed plan, refusals");
    return 0;
}
