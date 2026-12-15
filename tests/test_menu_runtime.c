#include "app_runtime.h"
#include "pursuit.h"
#include "yaw_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

AppParam g_app_param;
static uint32_t clock_us, requests;
static ControlSnapshot output;
static SideFeedback feedback;
static MotionRequest motion;
static float duty[2], brake[2];
static unsigned apply_calls, zero_calls;
static float gyro_raw = .02f, gyro_norm = .02f;

BoardIrqToken board_irq_save(void) { return 0; }
void board_irq_restore(BoardIrqToken t) { (void)t; }
void board_clock_tick(void) {}
uint32_t board_time_us(void) { return clock_us; }
uint32_t board_time_ms(void) { return clock_us / 1000; }
void app_exchange_publish_control(const ControlSnapshot *s) { output = *s; }
void app_exchange_read_motion(MotionRequest *r) { *r = motion; }
uint32_t app_exchange_take_requests(void) { uint32_t r = requests; requests = 0; return r; }
bool side_encoder_sample(float dt, uint32_t now, SideFeedback *s) { (void)dt; (void)now; *s = feedback; return s->valid; }
bool board_imu_init(void) { return true; }
int board_imu_read(bool calibration, float *z, float *norm, float *accel) {
    (void)calibration;
    *z = gyro_raw; *norm = gyro_norm; *accel = 1;
    return 1;
}
void motor_brake_zero(void) { duty[0] = duty[1] = brake[0] = brake[1] = 0; zero_calls++; }
void motor_apply(float l, float r, float bl, float br) { duty[0] = l; duty[1] = r; brake[0] = bl; brake[1] = br; apply_calls++; }
void motor_apply_forward(float l, float r) { motor_apply(l, r, 0, 0); }
/* 遥控/巡线切换用到的接口 */
char remote_cmd; uint32_t remote_age = UINT32_MAX;
void board_uart3_own_rx(void) {}
char board_uart3_last_command(uint32_t *age_ms) { if (age_ms) *age_ms = remote_age; return remote_cmd; }
bool camera_frame_set_running(bool running) { (void)running; return true; }
static uint32_t published_requests;
void app_exchange_request(uint32_t r) { published_requests |= r; }
uint32_t take_published_requests(void) { uint32_t r = published_requests; published_requests = 0; return r; }
void board_motor_write_en(SideId side, uint32_t d) { duty[side] = (float)d / 10000.f; }

static void tick(uint32_t req) { clock_us += 5000; requests = req; app_control_tick_isr(); }
static void ticks(unsigned n) { while (n--) tick(0); }
static uint32_t frames;
/* A path frame for the current session, captured now. */
static void publish(float curvature, float speed) {
    motion = (MotionRequest){.session_id = output.session_id, .frame_id = ++frames, .capture_ms = board_time_ms(),
                             .curvature_cmd = curvature, .speed_target_mps = speed, .valid = true};
}
static void publish_lost(void) {
    publish(0, 0);
    motion.valid = false;
    motion.reused_path = true;
}
/* One tick per camera-like frame. */
static void follow(unsigned n, float curvature, float speed) {
    while (n--) { publish(curvature, speed); tick(0); }
}
static void gyro_ready(void) {
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms = board_time_ms(), .status = GYRO_READY, .angle_rad = 0});
}
static void reset(void) {
    param_defaults(&g_app_param);
    g_app_param.brake_duty = 0;
    memset(&feedback, 0, sizeof feedback);
    feedback.valid = true;
    memset(&motion, 0, sizeof motion);
    duty[0] = duty[1] = brake[0] = brake[1] = 0;
    requests = 0; frames = 0;
    app_control_init();
    app_control_camera_ready(true);
    tick(0);
}
/* Start a continuous run and wait until the car is following the path. */
static void start_run(float curvature, float speed) {
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_TUNE_WAIT);
    publish(curvature, speed);
    tick(0);
    assert(output.mode == RUN_TUNE_RUNNING);
}

/* Steering damping and the gyro latency compensation, both on top of the pursuit curvature. */
static void check_steering_refinements(void) {
    /* Damping: a jump of the aim curvature between frames is led by Kd * d(kappa)/dt, then it settles. */
    reset();
    start_run(0, 1.0f);
    follow(30, 0, 1.0f);
    assert(output.curvature_cmd == 0);
    publish(1.0f, 1.0f);
    tick(0);
    assert(output.curvature_cmd > 1.2f && output.curvature_cmd <= pursuit_curvature_limit(&g_app_param));
    follow(100, 1.0f, 1.0f);
    assert(fabsf(output.curvature_cmd - 1.0f) < 1e-3f);
    g_app_param.steer_kd_s = 0; /* Kd 0 passes the curvature through unchanged */
    follow(5, 0, 1.0f);
    publish(1.0f, 1.0f);
    tick(0);
    assert(output.curvature_cmd == 1.0f);
    tick(REQ_HALT);

    /* Gyro: the frame is aimed from the heading at arrival; a later left turn moves the aim point right. */
    reset();
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    gyro_ready();
    start_run(0, 1.0f);
    for (unsigned i = 0; i < 50; i++) { gyro_ready(); publish(0, 1.0f); tick(0); }
    gyro_ready();
    publish(0, 1.0f);
    motion.aim_dist_m = .5f;
    tick(0);
    assert(fabsf(output.curvature_cmd) < 1e-6f);               /* arrival: nothing has turned yet */
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms = board_time_ms(), .status = GYRO_READY, .angle_rad = .1f});
    tick(0);                                                   /* same frame, the car turned left by 0.1 rad */
    assert(!output.lost && fabsf(output.curvature_cmd - 2 * sinf(.1f) / .5f) < 1e-3f);
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms = board_time_ms(), .status = GYRO_READY, .angle_rad = -.1f});
    tick(0);
    assert(fabsf(output.curvature_cmd + 2 * sinf(.1f) / .5f) < 1e-3f); /* turned right: the point is on the left */
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;                  /* gyro loop off: no compensation */
    tick(0);
    assert(fabsf(output.curvature_cmd) < 1e-6f);
    tick(REQ_HALT);
}

/* After a hard turn, state 0 from vision locks the differential for a short travel. */
static void check_post_turn_lock(void) {
    reset();
    start_run(0, 1.0f);
    for (unsigned i = 0; i < 60; i++) { publish(5.0f, 1.0f); motion.element_known = true; tick(0); }
    assert(fabsf(output.omega_command_radps) > .5f);                 /* the hard turn steers */
    for (unsigned i = 0; i < 4; i++) { publish(.5f, 1.0f); motion.element_known = true; tick(0); }
    assert(output.omega_command_radps == 0 && output.omega_target_radps == 0); /* state 0: no differential */
    assert(fabsf(output.targets.left_mps - output.targets.right_mps) < .2f);
    /* A following bend releases the lock at once, without waiting for the distance. */
    publish(2.0f, 1.0f); motion.element_known = true; tick(0);
    assert(fabsf(output.omega_command_radps) > .1f);
    for (unsigned i = 0; i < 60; i++) { publish(5.0f, 1.0f); motion.element_known = true; tick(0); }
    for (unsigned i = 0; i < 4; i++) { publish(.5f, 1.0f); motion.element_known = true; tick(0); }
    assert(output.omega_command_radps == 0);
    feedback.rolling_m[0] = feedback.rolling_m[1] = 2 * APP_POST_TURN_HOLD_M;  /* travel past the hold */
    for (unsigned i = 0; i < 30; i++) { publish(.5f, 1.0f); motion.element_known = true; tick(0); }
    assert(fabsf(output.omega_command_radps) > .1f);                 /* the lock has ended */
    tick(REQ_HALT);
}

/* 遥控模式：命令直接驱动轮子，超时或 S 停；P 交回巡线 start。 */
static void check_remote(void) {
    reset();
    tick(REQ_REMOTE);
    assert(output.mode == RUN_REMOTE);
    remote_cmd = 'F'; remote_age = 0; tick(0);
    assert(duty[0] > 0 && duty[1] > 0 && brake[0] == 0 && brake[1] == 0);
    remote_cmd = 'B'; remote_age = 0; tick(0);
    assert(duty[0] == 0 && duty[1] == 0 && brake[0] > 0 && brake[1] > 0);   /* 后退 = 反向占空比 */
    remote_cmd = 'L'; remote_age = 0; tick(0);
    assert(duty[1] > 0 && brake[0] > 0 && duty[0] == 0);                    /* 原地左转：左反右正 */
    remote_cmd = 'R'; remote_age = 0; tick(0);
    assert(duty[0] > 0 && brake[1] > 0 && duty[1] == 0);
    remote_age = APP_REMOTE_TIMEOUT_MS + 1; tick(0);                        /* 超时停车 */
    assert(duty[0] == 0 && duty[1] == 0 && brake[0] == 0 && brake[1] == 0);
    remote_cmd = 'F'; remote_age = 0; tick(0);
    remote_cmd = 'X'; remote_age = 0; tick(0);                              /* STOP：立即回静止 */
    assert(output.mode == RUN_STATIC_DEBUG && output.reason == STOP_LOCAL);
    assert(duty[0] == 0 && duty[1] == 0 && brake[0] == 0 && brake[1] == 0);
    tick(REQ_REMOTE); assert(output.mode == RUN_REMOTE);
    remote_cmd = 'P'; remote_age = 0; tick(0);                              /* 交回巡线 */
    assert((take_published_requests() & REQ_TRACK_START) != 0);
    tick(REQ_HALT);
    remote_cmd = 0; remote_age = UINT32_MAX;
}

int main(void) {
    check_remote();
    check_post_turn_lock();
    check_steering_refinements();
    /* Idle: nothing is driven. */
    reset();
    assert(output.mode == RUN_STATIC_DEBUG && output.duty[0] == 0 && output.duty[1] == 0);

    /* Start: the first frame of the new session begins the run; the wheels follow the plan. */
    start_run(0, 1.0f);
    assert(output.session_id == 2 && output.reason == STOP_NONE);
    follow(200, 0, 1.0f);
    assert(output.mode == RUN_TUNE_RUNNING && !output.lost);
    assert(fabsf(output.targets.left_mps - 1) < .01f && fabsf(output.targets.right_mps - 1) < .01f);
    assert(output.duty[0] > 0 && output.duty[0] <= g_app_param.duty_limit && duty[0] > 0);
    assert(fabsf(output.speed_plan_mps - 1) < 1e-6f && output.curvature_cmd == 0);

    /* A right-hand curve (kappa > 0) makes the right wheel the slow one: omega = -v * kappa. */
    follow(200, 3.0f, 1.0f);
    assert(output.targets.left_mps > output.targets.right_mps);
    assert(fabsf(output.omega_target_radps + 3.0f) < .05f);
    assert(fabsf(output.targets.model_omega_radps + 3.0f) < .1f);
    follow(200, -3.0f, 1.0f);
    assert(output.targets.left_mps < output.targets.right_mps);
    assert(output.omega_command_radps == output.omega_target_radps); /* no yaw loop: pass through */
    /* The turn command is low-passed: a frame-to-frame curvature step cannot step the wheel targets. */
    publish(3.0f, 1.0f);
    tick(0);
    assert(fabsf(output.omega_target_radps - 3.0f) < 1.2f);          /* one tick moves ~11% of the step, not all of it */
    follow(200, 3.0f, 1.0f);
    assert(fabsf(output.omega_target_radps + 3.0f) < .05f);          /* settled after ~15 ms */

    /* Roundabout exit kick: one frame that enters element 4 adds 0.5 m/s to both wheel targets for
     * APP_EXIT_KICK_MS, then they drop straight back; the planned common speed is untouched. */
    follow(300, 0, 1.0f);
    assert(fabsf(output.targets.left_mps - 1) < .01f && fabsf(output.targets.right_mps - 1) < .01f);
    publish(0, 1.0f); motion.exit_kick = true; tick(0);
    assert(fabsf(output.targets.left_mps - 1.5f) < .01f && fabsf(output.targets.right_mps - 1.5f) < .01f);
    assert(fabsf(output.targets.model_v_mps - 1.5f) < .01f);
    for (unsigned i = 0; i < 3; i++) {                     /* the same frame stays on the mailbox: no re-trigger */
        tick(0);
        assert(fabsf(output.targets.left_mps - 1.5f) < .01f && fabsf(output.targets.right_mps - 1.5f) < .01f);
    }
    follow(APP_EXIT_KICK_MS / 5 - 4, 0, 1.0f);             /* new frames without a kick, up to just before the end */
    assert(fabsf(output.targets.left_mps - 1.5f) < .01f && fabsf(output.targets.right_mps - 1.5f) < .01f);
    follow(1, 0, 1.0f);                                    /* APP_EXIT_KICK_MS after the start: back at once */
    assert(fabsf(output.targets.left_mps - 1) < .01f && fabsf(output.targets.right_mps - 1) < .01f);
    follow(2, 0, 1.0f);
    assert(fabsf(output.targets.left_mps - 1) < .01f);      /* and it does not come back by itself */
    publish(0, 1.0f); motion.exit_kick = true; tick(0);    /* a later entry kicks again */
    assert(fabsf(output.targets.left_mps - 1.5f) < .01f);
    follow(APP_EXIT_KICK_MS / 5 + 2, 0, 1.0f);
    assert(fabsf(output.targets.left_mps - 1) < .01f);
    /* The kick follows a turn: both wheels move by the same amount, the difference is unchanged. */
    follow(200, 3.0f, 1.0f);
    float diff = output.targets.left_mps - output.targets.right_mps;
    publish(3.0f, 1.0f); motion.exit_kick = true; tick(0);
    assert(fabsf((output.targets.left_mps - output.targets.right_mps) - diff) < .02f);
    follow(APP_EXIT_KICK_MS / 5 + 2, 3.0f, 1.0f);
    /* A kick with a lost line still applies (the car is leaving the ring blind), but a stale frame does not. */
    follow(100, 0, 1.0f);
    publish_lost(); motion.exit_kick = true; tick(0);
    assert(fabsf(output.targets.left_mps - 1.5f) < .02f);
    follow(APP_EXIT_KICK_MS / 5 + 2, 0, 1.0f);
    publish(0, 1.0f); motion.exit_kick = true; motion.capture_ms -= APP_TUNE_FRAME_AGE_MS + 10; tick(0);
    assert(output.targets.left_mps < 1.1f);                 /* no +0.5 (the stale frame itself only slows the car) */
    /* The wheel target is capped by the global speed ceiling. */
    follow(500, 0, 4.8f);
    publish(0, 4.8f); motion.exit_kick = true; tick(0);
    assert(output.targets.left_mps <= APP_MAX_SPEED_MPS + 1e-4f && output.targets.left_mps > 4.9f);
    follow(300, 0, 1.0f);

    /* 内轮反转关掉时（inner_reverse = 0）：内轮停，外轮加码。 */
    g_app_param.inner_reverse = 0;
    follow(300, 20.0f, .4f);
    assert(output.targets.right_mps == 0 && output.targets.left_mps > .4f);
    assert(output.targets.left_mps <= g_app_param.speed_max_mps * APP_TURN_OUTER_RATIO + 1e-4f);
    assert(fabsf(output.targets.model_v_mps - .5f * output.targets.left_mps) < 1e-4f && output.duty[1] >= 0);
    /* 打开内轮反转：内轮反向（占空比为负），外轮不再被推到那么高。 */
    g_app_param.inner_reverse = APP_INNER_REVERSE_DEFAULT;
    follow(300, 20.0f, .4f);
    assert(output.targets.right_mps < 0 && output.targets.left_mps > .4f);
    assert(output.duty[1] < 0);                       /* 内轮走反向占空比 */
    assert(output.targets.left_mps < g_app_param.speed_max_mps * APP_TURN_OUTER_RATIO);
    follow(300, 0, 1.0f);
    assert(fabsf(output.targets.left_mps - 1) < .01f && fabsf(output.targets.right_mps - 1) < .01f);
    follow(200, -3.0f, 1.0f);

    /* Lost line: keep the arc, fade it to straight over APP_LOST_HOLD_M of travel. */
    follow(100, 2.0f, 1.0f);
    float k_before = output.curvature_cmd;
    assert(fabsf(k_before - 2.0f) < 1e-3f); /* the steering damping term has almost died out */
    publish_lost();
    tick(0);
    assert(output.lost && fabsf(output.curvature_cmd - 2.0f) < 1e-3f);      /* no travel yet */
    assert(fabsf(output.speed_plan_mps - 1.0f) < 1e-6f);                    /* a short loss keeps the speed */
    feedback.rolling_m[0] = feedback.rolling_m[1] = .5f * APP_LOST_HOLD_M;
    tick(0);
    assert(output.lost && fabsf(output.curvature_cmd - 1.0f) < 1e-3f);     /* half way */
    feedback.rolling_m[0] = feedback.rolling_m[1] = 2 * APP_LOST_HOLD_M;
    tick(0);
    assert(output.curvature_cmd == 0);                                      /* fully faded */
    ticks(APP_LOST_SLOW_MS / 5 + 2);
    assert(output.lost && fabsf(output.speed_plan_mps - fmaxf(g_app_param.speed_min_mps, .6f)) < 1e-4f);
    assert(output.mode == RUN_TUNE_RUNNING);
    /* A pivot barely moves the car, so the held arc also runs out in time, without any wheel travel. */
    follow(100, 6.0f, 1.0f);
    publish_lost();
    feedback.rolling_m[0] = feedback.rolling_m[1] = 0;
    tick(0);
    assert(output.lost && fabsf(output.curvature_cmd - 6.0f) < .5f);            /* inside the full-hold time */
    ticks((APP_LOST_HOLD_FULL_MS + APP_LOST_HOLD_FADE_MS) / 5 + 6);
    assert(output.lost && output.curvature_cmd == 0);                             /* gone, no distance needed */
    /* A fresh path ends the loss at once. */
    publish(1.0f, 0.8f);
    tick(0);
    assert(!output.lost && fabsf(output.curvature_cmd - 1) < 1e-6f && fabsf(output.speed_plan_mps - .8f) < 1e-6f);

    /* Too long without a path: stop, new session, wait for the line again. */
    uint32_t session = output.session_id;
    publish_lost();
    ticks(APP_LOST_STOP_MS / 5 + 20);
    assert(output.mode == RUN_TUNE_WAIT && output.reason == STOP_VISION && output.session_id > session);
    assert(output.duty[0] == 0 && output.duty[1] == 0 && output.targets.left_mps == 0);
    /* Frames of the old session do not restart the run. */
    motion.session_id = session;
    ticks(20);
    assert(output.mode == RUN_TUNE_WAIT);
    /* After a vision stop three consecutive fresh frames are needed. */
    follow(1, 0, 1.0f); assert(output.mode == RUN_TUNE_WAIT);
    follow(1, 0, 1.0f); assert(output.mode == RUN_TUNE_WAIT);
    follow(1, 0, 1.0f); assert(output.mode == RUN_TUNE_RUNNING);

    /* Non-finite path data stops the car and needs a reset. */
    publish(NAN, 1.0f);
    tick(0);
    assert(output.mode == RUN_FAULT && output.reason == STOP_NONFINITE && output.duty[0] == 0);
    follow(5, 0, 1.0f);
    assert(output.mode == RUN_FAULT);
    tick(REQ_RESET);
    assert(output.mode == RUN_STATIC_DEBUG && output.reason == STOP_NONE);

    /* A halt in the middle of a kick ends it: nothing is left over when the run starts again. */
    reset();
    start_run(0, 1.0f);
    follow(300, 0, 1.0f);
    publish(0, 1.0f); motion.exit_kick = true; tick(0);
    assert(fabsf(output.targets.left_mps - 1.5f) < .02f);
    tick(REQ_HALT);
    assert(output.mode == RUN_STATIC_DEBUG && output.targets.left_mps == 0);
    start_run(0, 1.0f);
    follow(300, 0, 1.0f);
    assert(fabsf(output.targets.left_mps - 1) < .01f && fabsf(output.targets.right_mps - 1) < .01f);
    tick(REQ_HALT);

    /* Halt from the menu. */
    start_run(0, 1.0f);
    follow(50, 0, 1.0f);
    session = output.session_id;
    tick(REQ_HALT);
    assert(output.mode == RUN_STATIC_DEBUG && output.reason == STOP_LOCAL && output.session_id == session + 1);
    assert(output.duty[0] == 0 && duty[0] == 0 && duty[1] == 0);

    /* Track tune stops by itself after tune time; the main-page start does not. */
    reset();
    g_app_param.tune_duration_s = APP_TUNE_MIN_S;
    tick(REQ_TRACK_TUNE);
    follow(1, 0, 1.0f);
    assert(output.mode == RUN_TUNE_RUNNING && output.tune_remaining_ms > 0);
    follow((unsigned)(APP_TUNE_MIN_S * 1000 / 5) + 5, 0, 1.0f);
    assert(output.mode == RUN_STATIC_DEBUG && output.reason == STOP_TUNE_DONE);
    reset();
    g_app_param.tune_duration_s = APP_TUNE_MIN_S;
    start_run(0, 1.0f);
    follow((unsigned)(APP_TUNE_MIN_S * 1000 / 5) * 3, 0, 1.0f);
    assert(output.mode == RUN_TUNE_RUNNING && output.tune_remaining_ms == 0);

    /* Wait times out into a vision retry when no path ever arrives. */
    reset();
    tick(REQ_TRACK_START);
    ticks(APP_TUNE_WAIT_MS / 5 + 5);
    assert(output.mode == RUN_TUNE_WAIT && output.reason == STOP_VISION);

    /* Start refusals. */
    reset();
    g_app_param.speed_min_mps = 5; g_app_param.speed_max_mps = 1;      /* invalid parameters */
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_FAULT && output.reason == STOP_CONFIG);
    reset();
    app_control_camera_ready(false);
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_FAULT && output.reason == STOP_CONFIG);
    reset();
    feedback.valid = false;
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_FAULT && output.reason == STOP_ENCODER);
    reset();
    feedback.speed_mps[0] = .5f;                                        /* wheels turning */
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_FAULT && output.reason == STOP_ENCODER);

    /* Encoder loss while running no longer stops the car: the wheels keep their last good speed. */
    reset();
    start_run(0, 1.0f);
    follow(20, 0, 1.0f);
    feedback.valid = false;
    follow(500, 0, 1.0f);
    assert(output.mode == RUN_TUNE_RUNNING);
    assert(output.duty[0] >= 0 && output.duty[0] <= g_app_param.duty_limit);

    /* A late control tick is a fault. */
    reset();
    start_run(0, 1.0f);
    clock_us += 30000; publish(0, 1.0f); requests = 0; app_control_tick_isr();
    assert(output.mode == RUN_FAULT && output.reason == STOP_TIMING);

    /* Open-loop test and the wheel speed test (VOFA). */
    reset();
    tick(REQ_RUN5);
    assert(output.mode == RUN_DUTY_DEBUG && fabsf(duty[0] - .05f) < 1e-6f);
    tick(REQ_HALT);
    assert(output.mode == RUN_STATIC_DEBUG && duty[0] == 0);
    reset();
    tick(REQ_SPEED_DEBUG);
    assert(output.mode == RUN_STATIC_DEBUG);                            /* no target set */
    g_app_param.debug_speed_mps = .5f;
    tick(REQ_SPEED_DEBUG);
    assert(output.mode == RUN_SPEED_DEBUG);
    ticks(300);
    assert(fabsf(output.targets.left_mps - .5f) < .01f && fabsf(output.targets.right_mps - .5f) < .01f);
    assert(output.duty[0] > 0);

    /* Reverse braking: a wheel well above its target gets reverse torque; off by default. */
    feedback.speed_mps[0] = feedback.speed_mps[1] = 1.0f;
    ticks(1);
    assert(brake[0] == 0 && brake[1] == 0);
    g_app_param.brake_duty = .3f;
    ticks(1);
    assert(brake[0] > 0 && brake[1] > 0 && duty[0] == 0 && output.duty[0] < 0);
    feedback.speed_mps[0] = feedback.speed_mps[1] = .5f;
    ticks(1);
    assert(brake[0] == 0 && output.duty[0] >= 0);

    /* Yaw-rate loop (optional): needs a fresh gyro, amplifies the turn command by its feedback. */
    reset();
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_FAULT && output.reason == STOP_GYRO);     /* no gyro yet */
    tick(REQ_RESET);
    gyro_ready();
    tick(REQ_TRACK_START);
    assert(output.mode == RUN_TUNE_WAIT);
    publish(2.0f, 1.0f); gyro_ready(); tick(0);
    assert(output.mode == RUN_TUNE_RUNNING);
    for (unsigned i = 0; i < 100; i++) { gyro_ready(); publish(2.0f, 1.0f); tick(0); }
    assert(output.mode == RUN_TUNE_RUNNING);
    assert(fabsf(output.omega_command_radps) > fabsf(output.omega_target_radps));
    ticks(APP_GYRO_TIMEOUT_MS / 5 + 4);                                 /* the gyro goes stale */
    assert(output.mode == RUN_FAULT && output.reason == STOP_GYRO);
    /* yaw Kd: lead when the target moves, brake when it drops, nothing at steady state. */
    {
        AppParam q;
        param_defaults(&q);
        q.yaw_kp = 0; q.yaw_ki = 0; q.yaw_kd = .5f;
        float integr = 0, command;
        yaw_control_reset();
        assert(yaw_control_step(&integr, &q, 4, 0, .005f, false, &command) && fabsf(command - 4) < 1e-5f);
        assert(yaw_control_step(&integr, &q, 4, 0, .005f, false, &command) && fabsf(command - 4) < 1e-5f);
        assert(yaw_control_step(&integr, &q, 0, 4, .005f, false, &command) && command < -1);
        for (int i = 0; i < 300; i++)
            (void)yaw_control_step(&integr, &q, 0, 4, .005f, false, &command);
        assert(fabsf(command) < .1f);                       /* the derivative decays */
        yaw_control_reset();
        assert(yaw_control_step(&integr, &q, 4, 4, .005f, false, &command) && fabsf(command - 4) < 1e-5f);
        q.yaw_kd = APP_YAW_KD_MAX + .1f;
        assert(!yaw_control_step(&integr, &q, 1, 0, .005f, false, &command));
    }
    puts("PASS: run state machine: start, curvature to wheels, lost-line fade, vision timeout and retry, faults, tune, speed test, reverse brake, yaw loop");
    return 0;
}
