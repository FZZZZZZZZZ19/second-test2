#include "control_api.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void) {
    AppParam p;
    param_defaults(&p);
    const float dt = .005f;

    /* Speed PI: a stopped wheel with a target gets feedforward + Kp*e; the integral is bounded. */
    SpeedPiState pi = {0};
    float duty;
    assert(speed_pi_step(&pi, .5f, 0, dt, .2f, .4f, .1f, .2f, .25f, &duty));
    assert(duty > 0 && duty <= .25f);
    for (int i = 0; i < 2000; i++)
        assert(speed_pi_step(&pi, 5, 0, dt, .2f, .4f, .1f, .2f, .25f, &duty));
    assert(duty == .25f && pi.integral <= .2f + 1e-6f); /* saturated and wound-up no further */
    assert(!speed_pi_step(&pi, NAN, 0, dt, .2f, .4f, .1f, .2f, .25f, &duty) && duty == 0 && pi.integral == 0);
    assert(!speed_pi_step(&pi, -1, 0, dt, .2f, .4f, .1f, .2f, .25f, &duty)); /* no negative targets */
    assert(!speed_pi_step(&pi, 1, 0, 0, .2f, .4f, .1f, .2f, .25f, &duty));   /* bad dt */

    /* Signed PI: a negative target (inner wheel reversing) gives a negative duty. */
    SpeedPiState rev = {0};
    float rduty = 1;
    assert(speed_pi_step_signed(&rev, -.4f, 0, dt, .2f, .4f, .1f, .2f, .25f, &rduty));
    assert(rduty < 0 && rduty >= -.25f);
    for (int i = 0; i < 2000; i++)
        assert(speed_pi_step_signed(&rev, -.4f, 0, dt, .2f, .4f, .1f, .2f, .25f, &rduty));
    assert(fabsf(rduty + .25f) < 1e-3f);               /* saturated in reverse */
    rev = (SpeedPiState){0};
    assert(speed_pi_step_signed(&rev, -.4f, -.4f, dt, .2f, .4f, .1f, .2f, .25f, &rduty));
    assert(fabsf(rduty - (-.04f)) < 1e-5f);            /* at target: only feedforward */

    /* Reverse braking: only for a wheel clearly faster than its target and clearly moving. */
    assert(speed_brake_duty(.5f, .55f, .3f) == 0);     /* inside the dead band */
    assert(speed_brake_duty(.5f, 1.15f, 0) == 0);      /* feature off */
    assert(speed_brake_duty(.1f, .15f, .3f) == 0);     /* too slow to reverse */
    assert(fabsf(speed_brake_duty(.5f, 1.15f, .3f) - .25f) < 1e-5f); /* 0.5 * (1.15-.5-.15) */
    assert(speed_brake_duty(.0f, 2.0f, .3f) == .3f);   /* capped */
    assert(speed_brake_duty(.5f, NAN, .3f) == 0);

    /* Motion plan: straight, then a left-positive omega splits the wheels around the speed. */
    MotionPlanState s = {0};
    SideTargets t;
    float b = param_track(&p);
    p.inner_reverse = 0;   /* 先验证老行为：内轮停、外轮补 */
    for (int i = 0; i < 2000; i++)
        assert(motion_plan_step(&s, &p, 1.0f, 0, dt, &t));
    assert(fabsf(t.left_mps - 1) < 1e-4f && fabsf(t.right_mps - 1) < 1e-4f && !t.limited);
    for (int i = 0; i < 400; i++)
        assert(motion_plan_step(&s, &p, 1.0f, 2.0f, dt, &t));
    assert(fabsf(t.right_mps - t.left_mps - 2.0f * b) < 1e-4f);
    assert(fabsf(.5f * (t.left_mps + t.right_mps) - 1) < 1e-4f);
    assert(fabsf(t.model_omega_radps - 2.0f) < 1e-3f);

    /* Beyond 2v/b the slow wheel stops at 0 (never reverses) and the fast wheel carries w*b, capped at 1.5x max speed. */
    MotionPlanState pv = {0};
    p.speed_max_mps = 1.0f;
    p.outer_max = 2.0f; /* this block tests the pivot cap, not the outer-wheel limit */
    for (int i = 0; i < 400; i++)
        assert(motion_plan_step(&pv, &p, .4f, 50.0f, dt, &t));
    assert(t.limited && t.left_mps == 0);
    float cap = p.speed_max_mps * APP_TURN_OUTER_RATIO;
    assert(fabsf(t.right_mps - cap) < 1e-4f);                             /* fast wheel at the cap */
    assert(fabsf(pv.omega - cap / b) < 1e-3f);                            /* w = cap / b, 9 rad/s here */
    assert(fabsf(pv.speed - .4f) < 1e-5f);                                /* the common speed is not inflated */
    assert(fabsf(t.model_omega_radps - pv.omega) < 1e-3f);
    /* A request below the cap is met exactly while the slow wheel is stopped: w=5 -> right = 5*b. */
    for (int i = 0; i < 400; i++)
        assert(motion_plan_step(&pv, &p, .4f, 5.0f, dt, &t));
    assert(t.left_mps == 0 && fabsf(t.right_mps - 5.0f * b) < 1e-4f && fabsf(t.model_omega_radps - 5.0f) < 1e-3f);
    /* 外轮速度抑制：outer_max 把外轮目标压到 outer_max*speed_max，内轮按同一转角速率往下压
     * （不超过 inner_reverse 的反转下限）。 */
    {
        MotionPlanState ov = {0};
        p.speed_max_mps = 1.0f;
        p.inner_reverse = .35f;
        p.outer_max = .8f;                       /* 外轮最多 0.8 m/s */
        for (int i = 0; i < 400; i++)
            assert(motion_plan_step(&ov, &p, .4f, 50.0f, dt, &t));
        assert(fabsf(t.right_mps - .8f) < 1e-4f);              /* 外轮被削到上限 */
        assert(t.limited);                                     /* 规划被限制，yaw 环不积分 */
        assert(t.left_mps >= -.35f * t.right_mps - 1e-4f);     /* 内轮不低于反转下限 */
        assert(t.left_mps < 0);                                /* 仍在内轮反转 */
        /* 温和弯：外轮未超限时完全不受影响 */
        MotionPlanState ov2 = {0};
        for (int i = 0; i < 400; i++)
            assert(motion_plan_step(&ov2, &p, .4f, 1.5f, dt, &t));
        assert(!t.limited && fabsf(t.model_omega_radps - 1.5f) < 1e-3f);
        p.outer_max = APP_OUTER_MAX_DEFAULT;
    }

    /* 内轮反转：允许内轮反向到 -inner_reverse*外轮，外轮保持几何值不再加码。 */
    {
        MotionPlanState rv = {0};
        p.speed_max_mps = 1.0f;
        p.inner_reverse = .35f;
        p.outer_max = 2.0f; /* geometric outer wheel, no outer limit */
        for (int i = 0; i < 400; i++)
            assert(motion_plan_step(&rv, &p, .4f, 50.0f, dt, &t));
        assert(t.left_mps < 0 && t.right_mps > .4f);
        assert(t.left_mps >= -.35f * t.right_mps - 1e-4f);
        assert(fabsf(t.model_omega_radps - rv.omega) < 1e-3f);   /* 转角速率与请求一致 */
        assert(t.right_mps < rv.omega * b - 1e-3f);              /* 外轮不再被推到 w*b */
        assert(fabsf(.5f * (t.left_mps + t.right_mps) - .4f) < 1e-3f);
        p.inner_reverse = 0;
    }
    /* Back to straight: the speed returns to v, not to the pivot's wheel average. */
    for (int i = 0; i < 400; i++)
        assert(motion_plan_step(&pv, &p, .4f, 0, dt, &t));
    assert(fabsf(t.left_mps - .4f) < 1e-4f && fabsf(t.right_mps - .4f) < 1e-4f);
    /* The cap follows max speed: 2.8 m/s allows 4.2 m/s on the fast wheel, ~25 rad/s. */
    p.speed_max_mps = 2.8f;
    MotionPlanState fast = {0};
    for (int i = 0; i < 800; i++)
        assert(motion_plan_step(&fast, &p, .5f, 50.0f, dt, &t));
    assert(fabsf(fast.omega - 2.8f * APP_TURN_OUTER_RATIO / b) < 1e-2f && t.left_mps == 0);
    p.speed_max_mps = 1.0f;

    /* The turn rate cannot jump faster than the shock limit. */
    MotionPlanState f = {0};
    for (int i = 0; i < 400; i++)
        (void)motion_plan_step(&f, &p, 1.0f, 0, dt, &t);
    assert(motion_plan_step(&f, &p, 1.0f, 8.0f, dt, &t));
    assert(fabsf(f.omega - 8.0f) < 1e-4f && fabsf(f.omega) <= APP_YAW_SLEW_RADPS2 * dt + 1e-6f); /* no real slew limit */

    /* Speed ramps with accel / decel: 3 m/s2 for 0.1 s is 0.3 m/s. */
    p.accel_mps2 = 3.0f; p.decel_mps2 = 3.0f; /* this block checks a 3 m/s2 ramp */
    MotionPlanState r = {0};
    for (int i = 0; i < 20; i++)
        (void)motion_plan_step(&r, &p, 1.0f, 0, dt, &t);
    assert(fabsf(.5f * (r.left + r.right) - .3f) < 1e-3f);
    for (int i = 0; i < 400; i++)
        (void)motion_plan_step(&r, &p, 1.0f, 0, dt, &t);
    for (int i = 0; i < 20; i++)
        (void)motion_plan_step(&r, &p, 0, 0, dt, &t);
    assert(fabsf(.5f * (r.left + r.right) - .7f) < 1e-3f);

    /* Bad input is refused and the outputs are zeroed. */
    assert(!motion_plan_step(&r, &p, NAN, 0, dt, &t) && t.left_mps == 0);
    assert(!motion_plan_step(&r, &p, 1, 0, 0, &t));
    p.track_m = 0; p.effective_track_m = 0;
    assert(!motion_plan_step(&r, &p, 1, 0, dt, &t));
    puts("PASS: speed PI limits, reverse braking window, motion plan split/limit/slew/ramp");
    return 0;
}
