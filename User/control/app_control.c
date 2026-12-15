/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "app_runtime.h"
#include "control_api.h"
#include "pursuit.h"
#include "yaw_control.h"
#include <math.h>
#include <string.h>
static uint32_t debug_duty_ticks;
static ControlSnapshot status;
static MotionRequest good;      /* the newest fresh path */
static float good_dist_m;       /* wheel travel when `good` arrived, for the lost-line arc */
static SpeedPiState pi[2];
static MotionPlanState plan;
static uint32_t previous_us, tune_since;
static uint32_t tune_retry_last_frame;
static unsigned tune_retry_frames;
static bool tune_continuous;
static float last_track_speed;  /* last planned speed from a fresh path */
static volatile bool initialized, camera_ok;
static GyroMeasurement gyro_latest;
static float yaw_integral;
static bool prev_hard_turn, post_turn; /* post-turn differential lock (see APP_POST_TURN_HOLD_M) */
static float post_turn_dist0;
static float omega_lpf;         /* the turn command actually sent; low-passed against frame-rate steps */
static SteerRate steer;         /* d(kappa)/dt over fresh frames: the damping term */
static float good_gyro_angle;   /* gyro angle when `good` arrived */
static float good_rot0;         /* rotation between capture and arrival: gyro rate * age */
static bool kick_on;            /* roundabout-exit kick running */
static uint32_t kick_start_ms, kick_frame; /* when it started; frame that started it (one-shot per frame) */
void app_control_publish_gyro(const GyroMeasurement *measurement) {
    BoardIrqToken token = board_irq_save();
    gyro_latest = *measurement;
    board_irq_restore(token);
}
void app_control_camera_ready(bool ok) {
    BoardIrqToken t = board_irq_save();
    camera_ok = ok;
    board_irq_restore(t);
}
void app_control_init(void) {
    debug_duty_ticks = 3000;
    memset(&status, 0, sizeof(status));
    status.mode = RUN_STATIC_DEBUG;
    status.session_id = 1;
    memset(&good, 0, sizeof(good));
    memset(pi, 0, sizeof(pi));
    memset(&plan, 0, sizeof(plan));
    yaw_integral = 0;
    omega_lpf = 0;
    yaw_control_reset();
    prev_hard_turn = post_turn = false;
    last_track_speed = 0;
    good_dist_m = 0;
    steer_rate_reset(&steer);
    good_gyro_angle = good_rot0 = 0;
    kick_on = false;
    kick_frame = 0;
    previous_us = board_time_us();
    initialized = true;
    app_exchange_publish_control(&status);
}
static void clear_outputs(void) {
    memset(pi, 0, sizeof(pi));
    memset(&plan, 0, sizeof(plan));
    memset(&status.targets, 0, sizeof(status.targets));
    status.duty[0] = status.duty[1] = 0;
    status.curvature_cmd = status.speed_plan_mps = 0;
    status.lost = false;
    yaw_integral = 0;
    omega_lpf = 0;
    yaw_control_reset();
    prev_hard_turn = post_turn = false;
    kick_on = false;
    kick_frame = 0;
    steer_rate_reset(&steer);
}
static void fault(StopReason r) {
    status.mode = RUN_FAULT;
    status.reason = r;
    status.tune_remaining_ms = 0;
    motor_brake_zero();
    clear_outputs();
}
/* Stop and wait: a new session, so only frames captured from now on can restart the run. */
static void tune_wait(uint32_t now, StopReason reason) {
    status.mode = RUN_TUNE_WAIT;
    status.reason = reason;
    tune_since = now;
    tune_retry_frames = 0;
    status.session_id++;
    memset(&good, 0, sizeof(good));
    status.vision_age_ms = UINT32_MAX;
    motor_brake_zero();
    clear_outputs();
}
/* Wheel targets from a speed and a turn rate, then the speed loops. Optional reverse braking. */
static bool drive_wheels(float dt, float speed, float omega, float boost) {
    if (!motion_plan_step(&plan, &g_app_param, speed, omega, dt, &status.targets))
        return false;
    /* Extra speed on both wheels, added after the ramp so it appears and disappears at once and the planned
     * common speed (plan.speed) is untouched. */
    const float target[SIDE_COUNT] = {
        plan.left >= 0 ? fminf(plan.left + boost, APP_MAX_SPEED_MPS) : plan.left,
        plan.right >= 0 ? fminf(plan.right + boost, APP_MAX_SPEED_MPS) : plan.right};
    status.targets.left_mps = target[0];
    status.targets.right_mps = target[1];
    status.targets.model_v_mps += boost;
    const float kff[SIDE_COUNT] = {g_app_param.ff_left, g_app_param.ff_right};
    float brake[SIDE_COUNT] = {0, 0};
    for (unsigned i = 0; i < SIDE_COUNT; i++) {
        if (target[i] >= 0) {
            if (!speed_pi_step(&pi[i], target[i], status.feedback.speed_mps[i], dt,
                               g_app_param.speed_kp, g_app_param.speed_ki, kff[i],
                               g_app_param.integral_limit, g_app_param.duty_limit, &status.duty[i]))
                return false;
            brake[i] = speed_brake_duty(target[i], status.feedback.speed_mps[i], g_app_param.brake_duty);
            if (brake[i] > 0) {
                pi[i].integral = 0;
                status.duty[i] = -brake[i];
            }
        } else {
            /* 内轮反转：带符号 PI，负占空比走电机桥反向。车还在往前滚时它先全力制动再倒转。 */
            float d = 0;
            if (!speed_pi_step_signed(&pi[i], target[i], status.feedback.speed_mps[i], dt,
                                      g_app_param.speed_kp, g_app_param.speed_ki, kff[i],
                                      g_app_param.integral_limit, g_app_param.duty_limit, &d))
                return false;
            if (d <= 0) {
                brake[i] = -d;
                status.duty[i] = -brake[i];
            } else {
                brake[i] = 0;
                status.duty[i] = d;
            }
        }
    }
    motor_apply(brake[0] > 0 ? 0 : status.duty[0], brake[1] > 0 ? 0 : status.duty[1], brake[0], brake[1]);
    return true;
}
void app_control_tick_isr(void) {
    board_clock_tick();
    if (!initialized)
        return;
    uint32_t start = board_time_us(), now = board_time_ms(), elapsed = start - previous_us;
    previous_us = start;
    float dt = (float)elapsed * .000001f;
    status.stamp_ms = now;
    status.camera_ok = camera_ok;
    status.gyro = gyro_latest;
    if (status.gyro.status == GYRO_READY && now - status.gyro.stamp_ms > APP_GYRO_TIMEOUT_MS)
        status.gyro.status = GYRO_STALE;
    bool gyro_enabled = (g_app_param.flags & APP_FLAG_GYRO_LOOP) != 0;
    bool gyro_ready = status.gyro.status == GYRO_READY &&
                      isfinite(status.gyro.rate_radps) && isfinite(status.gyro.angle_rad);
    status.omega_target_radps = status.omega_command_radps = 0;
    if (!gyro_enabled || status.mode != RUN_TUNE_RUNNING)
        yaw_integral = 0;
    bool timing_ok = elapsed != 0 && elapsed <= 20000;
    if (!timing_ok) {
        if (status.mode == RUN_DUTY_DEBUG || status.mode == RUN_SPEED_DEBUG ||
            status.mode == RUN_TUNE_RUNNING)
            fault(STOP_TIMING);
        dt = .005f;
    }
    (void)side_encoder_sample(dt, now, &status.feedback);
    /* No encoder-validity stop during a run (user request): the wheel speeds keep their last good values
     * through a spike. Note that a real encoder loss leaves the speed loop flying blind. */
    const float dist_now_m = .5f * (status.feedback.rolling_m[0] + status.feedback.rolling_m[1]);
    MotionRequest incoming;
    app_exchange_read_motion(&incoming);
    if (incoming.session_id == status.session_id && incoming.valid &&
        (uint32_t)(now - incoming.capture_ms) <= APP_LOST_STOP_MS) {
        if (!isfinite(incoming.curvature_cmd) || !isfinite(incoming.speed_target_mps)) {
            if (status.mode == RUN_TUNE_RUNNING)
                fault(STOP_NONFINITE);
        } else if (!good.valid || good.frame_id != incoming.frame_id ||
                   good.session_id != incoming.session_id) {
            good = incoming;
            good_dist_m = dist_now_m;
            /* The frame is already `age` old: remember where the gyro was when it arrived and how
             * far the car turned while the frame was being processed. */
            float age_s = fminf((float)(uint32_t)(now - incoming.capture_ms) * .001f,
                                (float)APP_TUNE_FRAME_AGE_MS * .001f);
            good_gyro_angle = status.gyro.angle_rad;
            good_rot0 = gyro_ready ? status.gyro.rate_radps * age_s : 0;
            (void)steer_rate_update(&steer, incoming.curvature_cmd, incoming.capture_ms);
        }
    }
    status.vision_age_ms = good.valid ? now - good.capture_ms : UINT32_MAX;
    /* 上位机 STOP：巡线、遥控、等待中都能立即停车 */
    {
        uint32_t age = 0;
        char cmd = board_uart3_last_command(&age);
        bool busy_mode = status.mode == RUN_TUNE_RUNNING || status.mode == RUN_TUNE_WAIT ||
                         status.mode == RUN_REMOTE;
        bool fresh = cmd && age <= APP_REMOTE_TIMEOUT_MS;
        bool moving_cmd = cmd == 'F' || cmd == 'B' || cmd == 'L' || cmd == 'R';
        if (fresh && cmd == 'X' && busy_mode) {
            motor_brake_zero();
            status.app_started = false;
            clear_outputs();
            status.mode = RUN_STATIC_DEBUG;
            status.reason = STOP_LOCAL;
            status.session_id++;
        } else if (fresh && cmd == 'P' &&
                   (status.mode == RUN_STATIC_DEBUG || status.mode == RUN_REMOTE)) {
            /* 上位机 START：静止或遥控时都直接进入巡线（相机先开） */
            if (!camera_ok) (void)camera_frame_set_running(true);
            app_control_camera_ready(true);
            app_exchange_request(REQ_TRACK_START);
            status.app_started = true;
            status.mode = RUN_STATIC_DEBUG;
            status.reason = STOP_NONE;
            status.session_id++;
            clear_outputs();
            motor_brake_zero();
        } else if (fresh && moving_cmd && status.mode == RUN_STATIC_DEBUG) {
            /* 收到方向键就自动接管：不用先在车上进 remote */
            if (!camera_ok) (void)camera_frame_set_running(true);
            app_control_camera_ready(true);
            clear_outputs();
            motor_brake_zero();
            status.mode = RUN_REMOTE;
            status.reason = STOP_NONE;
            status.session_id++;
        }
    }
    uint32_t requests = app_exchange_take_requests();
    if (requests & REQ_HALT) {
        motor_brake_zero();
        memset(&good, 0, sizeof(good));
        clear_outputs();
        if (status.mode != RUN_FAULT)
            status.mode = RUN_STATIC_DEBUG;
        status.reason = STOP_LOCAL;
        status.tune_remaining_ms = 0;
        status.session_id++;
        requests = 0;
    } else if (status.mode == RUN_FAULT && (requests & REQ_RESET)) {
        status.mode = RUN_STATIC_DEBUG;
        status.reason = STOP_NONE;
        status.session_id++;
        memset(&good, 0, sizeof(good));
        clear_outputs();
        requests = 0;
    } else if (status.mode == RUN_STATIC_DEBUG && (requests & (REQ_TRACK_TUNE | REQ_TRACK_START))) {
        tune_continuous = (requests & REQ_TRACK_START) != 0;
        last_track_speed = 0;
        tune_wait(now, STOP_NONE);
        if (!camera_ok || !param_valid(&g_app_param)) fault(STOP_CONFIG);
        else if (gyro_enabled && !gyro_ready) fault(STOP_GYRO);
        else if (!status.feedback.valid || !(fabsf(status.feedback.speed_mps[0]) < .03f) ||
                 !(fabsf(status.feedback.speed_mps[1]) < .03f)) fault(STOP_ENCODER);
        requests = 0;
    } else if (status.mode == RUN_STATIC_DEBUG && (requests & REQ_REMOTE)) {
        if (!camera_ok) (void)camera_frame_set_running(true);   /* 遥控也要有画面 */
        app_control_camera_ready(true);
        motor_brake_zero();
        clear_outputs();
        status.mode = RUN_REMOTE;
        status.reason = STOP_NONE;
        status.session_id++;
        requests = 0;
    } else if (status.mode == RUN_STATIC_DEBUG && (requests & (REQ_RUN30 | REQ_RUN5 | REQ_SPEED_DEBUG))) {
        bool speed_test = (requests & REQ_SPEED_DEBUG) != 0;
        if (!speed_test || (status.feedback.valid && param_valid(&g_app_param) && g_app_param.debug_speed_mps > 0)) {
            debug_duty_ticks = (requests & REQ_RUN5) ? 500 : 3000;
            status.mode = speed_test ? RUN_SPEED_DEBUG : RUN_DUTY_DEBUG;
            status.reason = STOP_NONE;
            clear_outputs();
            status.session_id++;
        }
        requests = 0;
    }
    status.tune_remaining_ms = 0;
    if (status.mode == RUN_TUNE_WAIT || status.mode == RUN_TUNE_RUNNING) {
        uint32_t duration_ms = (uint32_t)(g_app_param.tune_duration_s * 1000.0f + .5f);
        bool tune_fresh = good.valid && good.session_id == status.session_id &&
                          status.vision_age_ms <= APP_TUNE_FRAME_AGE_MS && status.feedback.valid;
        bool current = incoming.session_id == status.session_id;
        bool usable = current && incoming.valid;
        if (status.mode == RUN_TUNE_RUNNING && !tune_continuous && now - tune_since >= duration_ms) {
            motor_brake_zero();
            clear_outputs();
            status.mode = RUN_STATIC_DEBUG;
            status.reason = STOP_TUNE_DONE;
            status.session_id++;
            memset(&good, 0, sizeof(good));
        } else if (gyro_enabled && !gyro_ready) fault(STOP_GYRO);
        else if (!camera_ok) fault(STOP_CONFIG);
        else if (status.mode == RUN_TUNE_WAIT) {
            bool retry = status.reason == STOP_VISION;
            bool stopped = fabsf(status.feedback.speed_mps[0]) < .03f &&
                           fabsf(status.feedback.speed_mps[1]) < .03f;
            bool can_start = tune_fresh && usable && incoming.frame_id == good.frame_id &&
                             good.speed_target_mps > 0 && stopped;
            if (retry) {
                if (!can_start)
                    tune_retry_frames = 0;
                else if (!tune_retry_frames || incoming.frame_id != tune_retry_last_frame) {
                    tune_retry_last_frame = incoming.frame_id;
                    tune_retry_frames++;
                }
                can_start = can_start && tune_retry_frames >= APP_TUNE_RETRY_FRAMES;
            }
            if (can_start) {
                status.mode = RUN_TUNE_RUNNING;
                status.reason = STOP_NONE;
                tune_since = now;
                last_track_speed = good.speed_target_mps;
            } else if (!retry && now - tune_since >= APP_TUNE_WAIT_MS)
                tune_wait(now, STOP_VISION);
        } else if (status.vision_age_ms > APP_LOST_STOP_MS)
            tune_wait(now, STOP_VISION); /* no fresh path for too long: stop and wait for the line */
        if (status.mode == RUN_TUNE_RUNNING && !tune_continuous)
            status.tune_remaining_ms = duration_ms - (now - tune_since);
    }
    if (status.mode == RUN_DUTY_DEBUG) {
        /* Explicit open-loop diagnostic command, independent of racing duty_limit. */
        status.duty[0] = status.duty[1] = debug_duty_ticks / 10000.0f;
        board_motor_write_en(SIDE_LEFT, debug_duty_ticks);
        board_motor_write_en(SIDE_RIGHT, debug_duty_ticks);
    } else if (status.mode == RUN_SPEED_DEBUG) {
        if (!param_valid(&g_app_param)) fault(STOP_ENCODER);
        else if (!drive_wheels(dt, g_app_param.debug_speed_mps, 0, 0)) fault(STOP_NONFINITE);
    } else if (status.mode == RUN_TUNE_RUNNING) {
        {
            /* Roundabout exit: a fresh frame says vision just entered element 4. Start the kick once per frame;
             * it ends by itself after APP_EXIT_KICK_MS. */
            if (incoming.session_id == status.session_id && incoming.exit_kick && incoming.frame_id != kick_frame &&
                (uint32_t)(now - incoming.capture_ms) <= APP_TUNE_FRAME_AGE_MS) {
                kick_frame = incoming.frame_id;
                kick_start_ms = now;
                kick_on = true;
            }
            if (kick_on && (uint32_t)(now - kick_start_ms) >= APP_EXIT_KICK_MS)
                kick_on = false;
            const float boost = kick_on ? APP_EXIT_KICK_MPS : 0;
            /* The latest frame lost the line, or the newest fresh path has grown old. */
            bool lost = !good.valid || good.session_id != status.session_id ||
                        status.vision_age_ms > APP_TUNE_FRAME_AGE_MS ||
                        (incoming.session_id == status.session_id && incoming.reused_path);
            float curvature, speed;
            if (!lost) {
                const float kmax = pursuit_curvature_limit(&g_app_param);
                curvature = good.curvature_cmd;
                /* Gyro: aim from the heading the car has now, not the one at capture time. */
                if (gyro_enabled && gyro_ready)
                    curvature = pursuit_latency_curvature(curvature, good.aim_dist_m,
                        status.gyro.angle_rad - good_gyro_angle + good_rot0, kmax);
                /* Damping: lead by the filtered change of the aim curvature between frames. */
                curvature = app_clamp(curvature + g_app_param.steer_kd_s * steer.rate, -kmax, kmax);
                speed = good.speed_target_mps;
                last_track_speed = speed;
            } else {
                /* Keep the last arc, fading to straight over APP_LOST_HOLD_M of travel; slow down
                 * once the loss lasts: a few lost frames must not make the car chatter. */
                float travelled = fmaxf(dist_now_m - good_dist_m, 0);
                /* A pivot covers little distance but turns fast, so the hold also runs out in time. */
                float held_ms = (float)status.vision_age_ms - (float)APP_LOST_HOLD_FULL_MS;
                float time_fade = app_clamp(1 - held_ms / (float)APP_LOST_HOLD_FADE_MS, 0, 1);
                curvature = good.valid ? good.curvature_cmd * time_fade *
                                             app_clamp(1 - travelled / APP_LOST_HOLD_M, 0, 1) : 0;
                speed = status.vision_age_ms <= APP_LOST_SLOW_MS
                            ? last_track_speed
                            : fmaxf(g_app_param.speed_min_mps, last_track_speed * APP_LOST_SPEED_RATIO);
            }
            /* The wheels follow the arc at the speed the plan is commanding now. */
            float omega = -pursuit_turn_speed(&g_app_param, fmaxf(plan.speed, 0), curvature) * curvature;
            /* The curvature only changes once per camera frame. Without this the wheel targets would step
             * at the frame rate, which the wheel loops turn into a visible high-frequency wobble. */
            omega_lpf += app_clamp(dt / (APP_TURN_LPF_S + dt), 0, 1) * (omega - omega_lpf);
            omega = omega_lpf;
            /* Post-turn lock: a hard turn just ended and vision reports state 0 -> no more differential for a
             * short travel, so the car runs out of the corner straight instead of swinging. */
            if (!lost) {
                if (fabsf(good.curvature_cmd) >= APP_TURN_KAPPA_LO) {
                    prev_hard_turn = true;
                    post_turn = false;
                } else if (prev_hard_turn && good.element_known && good.element_state == 0) {
                    prev_hard_turn = false;
                    post_turn = true;
                    post_turn_dist0 = dist_now_m;
                }
                if (good.element_known && good.element_state != 0)
                    prev_hard_turn = post_turn = false;
                if (fabsf(good.curvature_cmd) >= APP_POST_TURN_RELEASE_KAPPA)
                    post_turn = false; /* continuous bends: the next one is not blocked */
            }
            if (post_turn && dist_now_m - post_turn_dist0 > APP_POST_TURN_HOLD_M)
                post_turn = false;
            const bool lock = post_turn && fabsf(curvature) < APP_POST_TURN_RELEASE_KAPPA;
            if (lock) {
                omega = 0;
                omega_lpf = 0;
            }
            bool ok = true;
            StopReason failure = STOP_NONFINITE;
            status.omega_target_radps = omega;
            if (gyro_enabled) {
                ok = gyro_ready && yaw_control_step(&yaw_integral, &g_app_param, omega,
                         status.gyro.rate_radps, dt, status.targets.limited, &omega);
                if (!ok)
                    failure = STOP_GYRO;
            }
            if (lock) {
                omega = 0; /* the yaw loop must not recreate the differential either */
                yaw_integral = 0;
            }
            status.omega_command_radps = ok ? omega : 0;
            status.curvature_cmd = curvature;
            status.speed_plan_mps = speed;
            status.lost = lost;
            if (ok)
                ok = drive_wheels(dt, speed, omega, boost);
            if (!ok)
                fault(failure);
        }
    } else if (status.mode == RUN_REMOTE) {
        uint32_t age = 0;
        char cmd = board_uart3_last_command(&age);
        const float d = g_app_param.remote_duty;   /* 遥控专用占空比 */
        if (!status.feedback.valid) {
            /* 遥控下编码器异常只停车，不要锁死模式（否则后续命令全被忽略） */
            motor_brake_zero();
            status.duty[0] = status.duty[1] = 0;
        } else if (cmd == 0 || age > APP_REMOTE_TIMEOUT_MS || cmd == 'S') {
            motor_brake_zero();                      /* 松手/超时：停 */
            status.duty[0] = status.duty[1] = 0;
        } else {
            switch (cmd) {
            case 'F': motor_apply_forward(d, d); status.duty[0] = status.duty[1] = d; break;
            case 'B': motor_apply(0, 0, d, d); status.duty[0] = status.duty[1] = -d; break;
            case 'L': motor_apply(0, d, d, 0); status.duty[0] = -d; status.duty[1] = d; break;
            case 'R': motor_apply(d, 0, 0, d); status.duty[0] = d; status.duty[1] = -d; break;
            default: motor_brake_zero(); status.duty[0] = status.duty[1] = 0; break;
            }
        }
    } else {
        memset(&status.targets, 0, sizeof(status.targets));
        motor_brake_zero();
        status.duty[0] = status.duty[1] = 0;
        memset(pi, 0, sizeof(pi));
        memset(&plan, 0, sizeof(plan));
    }
    uint32_t used_us = board_time_us() - start;
    if (used_us > status.control_max_us)
        status.control_max_us = used_us;
    if (used_us > 4000) {
        status.overruns++;
        if (status.overruns >= 3 && (status.mode == RUN_DUTY_DEBUG || status.mode == RUN_SPEED_DEBUG ||
                                   status.mode == RUN_TUNE_RUNNING))
            fault(STOP_TIMING);
    }
    app_exchange_publish_control(&status);
}
