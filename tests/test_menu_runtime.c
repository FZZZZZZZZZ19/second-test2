
#include "app_runtime.h"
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
static float duty[2];
static float gyro_raw=.02f, gyro_norm=.02f;
static int gyro_result=1;
static unsigned gyro_reads;
BoardIrqToken board_irq_save(void) { return 0; }
void board_irq_restore(BoardIrqToken t) { (void)t; }
void board_clock_tick(void) {}
uint32_t board_time_us(void) { return clock_us; }
uint32_t board_time_ms(void) { return clock_us/1000; }
void app_exchange_publish_control(const ControlSnapshot *s) { output=*s; }
void app_exchange_read_motion(MotionRequest *r) { *r=motion; }
uint32_t app_exchange_take_requests(void) { uint32_t r=requests; requests=0; return r; }
bool side_encoder_sample(float dt, uint32_t now, SideFeedback *s) { (void)dt;(void)now;*s=feedback;return s->valid; }
bool board_imu_init(void) { return true; }
int board_imu_read(bool calibration,float *z,float *norm,float *accel) {
    (void)calibration;
    gyro_reads++;
    *z=gyro_raw; *norm=gyro_norm; *accel=1;
    return gyro_result;
}
void motor_brake_zero(void) { duty[0]=duty[1]=0; }
void motor_apply_forward(float l,float r) { duty[0]=l;duty[1]=r; }
void board_motor_write_en(SideId side,uint32_t d) { duty[side]=d/10000.f; }
static void tick(uint32_t req) { clock_us+=5000; requests=req; app_control_tick_isr(); }
static void publish_tune_frame(void) {
    static uint32_t frame_id;
    motion=(MotionRequest){.session_id=output.session_id,.frame_id=++frame_id,.capture_ms=board_time_ms(),
                           .valid=true,.confidence=60,.speed_cap_mps=1,.omega_raw=-.4f};
}
static void publish_lost_frame(void) {
    publish_tune_frame();
    motion.valid=false;
}
static float corner_target; /* turn target carried on the cue frame; 0 = default quarter turn */
static void tick_corner(int8_t direction, float angle_rad) {
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
        .status=GYRO_READY,.angle_rad=angle_rad});
    publish_tune_frame();
    motion.corner_direction=direction;
    motion.corner_angle_rad=corner_target;
    motion.omega_raw=0;
    tick(0);
}
static void tick_reused(float angle_rad) {
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
        .status=GYRO_READY,.angle_rad=angle_rad});
    publish_tune_frame(); motion.reused_path=true;
    tick(0);
    assert(output.mode==RUN_TUNE_RUNNING); /* Reused frames never drop the run. */
}
static void check_corner_rearm(void) {
    /* A same-side corner cue that arrives on reused (returned) frames must start a turn,
     * but a lingering cue closer than the re-arm distance must not restart it. */
    float original_tune_speed=g_app_param.tune_speed_mps;
    float original_speed_limit=g_app_param.speed_limit_mps;
    g_app_param.tune_speed_mps=.30f;
    g_app_param.speed_limit_mps=.60f;
    g_app_param.corner_rearm_m=.25f;
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    const float base=.8f;
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base});
    tick(REQ_TRACK_START);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING);
    for (unsigned i=0;i<250;i++) {
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
            .status=GYRO_READY,.angle_rad=base});
        publish_tune_frame(); motion.direction_rad=0; motion.corner_direction=0;
        tick(0);
    }
    tick_corner(-1,base);
    tick_reused(base-.60f);
    tick_reused(base-1.20f);
    tick_reused(base-1.50f);
    /* Lingering reused cue 0.10 m after the finished turn: ignored. */
    for (unsigned i=0;i<5;i++) {
        feedback.rolling_m[0]+=.02f; feedback.rolling_m[1]+=.02f;
        /* Residual already turned out: gyro sits at the full 90 degree goal. */
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base-1.57079633f});
        publish_tune_frame(); motion.reused_path=true; motion.corner_direction=-1;
        tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && fabsf(output.omega_target_radps)<1e-6f);
    }
    /* Past 0.25 m: the same-side cue on a reused frame starts a new turn. */
    for (unsigned i=0;i<10;i++) {
        feedback.rolling_m[0]+=.02f; feedback.rolling_m[1]+=.02f;
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base-1.50f});
        publish_tune_frame(); motion.reused_path=true; motion.corner_direction=-1;
        tick(0);
    }
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_target_radps<0);
    tick_reused(base-2.10f);
    assert(output.omega_target_radps<0);
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    g_app_param.corner_rearm_m=APP_CORNER_REARM_DEFAULT_CM/100.0f;
    g_app_param.tune_speed_mps=original_tune_speed;
    g_app_param.speed_limit_mps=original_speed_limit;
}
static void check_corner_rearm_same_frame(void) {
    /* Regression: after a turn finishes on a reused frame, that frame's id stays the same
     * while the car drives on. A same-side cue on that same frame must re-arm by distance
     * alone, not wait for a fresh frame. */
    float original_tune_speed=g_app_param.tune_speed_mps;
    float original_speed_limit=g_app_param.speed_limit_mps;
    g_app_param.tune_speed_mps=.30f;
    g_app_param.speed_limit_mps=.60f;
    g_app_param.corner_rearm_m=.25f;
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    const float base=.8f;
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base});
    tick(REQ_TRACK_START);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING);
    for (unsigned i=0;i<250;i++) {
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
            .status=GYRO_READY,.angle_rad=base});
        publish_tune_frame(); motion.direction_rad=0; motion.corner_direction=0;
        tick(0);
    }
    tick_corner(-1,base);
    tick_reused(base-.60f);
    tick_reused(base-1.20f);
    tick_reused(base-1.50f); /* turn finishes on this reused frame */
    const uint32_t frozen=motion.frame_id;
    /* Same reused frame keeps its id; cue still visible, car moves 0.10 m: must be ignored. */
    for (unsigned i=0;i<5;i++) {
        feedback.rolling_m[0]+=.02f; feedback.rolling_m[1]+=.02f;
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base-1.57079633f});
        motion.frame_id=frozen; motion.valid=true; motion.confidence=60; motion.reused_path=true;
        motion.corner_direction=-1; motion.capture_ms=board_time_ms();
        tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && fabsf(output.omega_target_radps)<1e-6f);
    }
    /* Past 0.25 m on the same frame: the cue must start a new turn without a fresh frame. */
    for (unsigned i=0;i<10;i++) {
        feedback.rolling_m[0]+=.02f; feedback.rolling_m[1]+=.02f;
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=base-1.50f});
        motion.frame_id=frozen; motion.valid=true; motion.confidence=60; motion.reused_path=true;
        motion.corner_direction=-1; motion.capture_ms=board_time_ms();
        tick(0);
    }
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_target_radps<0);
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    g_app_param.corner_rearm_m=APP_CORNER_REARM_DEFAULT_CM/100.0f;
    g_app_param.tune_speed_mps=original_tune_speed;
    g_app_param.speed_limit_mps=original_speed_limit;
}
static void check_derived_corner_target(void) {
    /* A 60 degree bend's cue turns to its own target, not to 90 degrees. */
    float original_speed_limit=g_app_param.speed_limit_mps;
    float original_tune_speed=g_app_param.tune_speed_mps;
    g_app_param.tune_speed_mps=.30f;
    g_app_param.speed_limit_mps=.60f;
    g_app_param.corner_rearm_m=.25f;
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=.4f});
    tick(REQ_TRACK_START);
    corner_target=1.05f;
    tick_corner(-1,.4f);
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_target_radps<0);
    tick_corner(-1,-.55f); /* turned 0.95 of 1.05 rad */
    assert(output.omega_target_radps<0);
    tick_corner(-1,-.60f); /* turned 1.00: within the finish margin of the 60 degree target */
    assert(fabsf(output.omega_target_radps)<1e-6f);
    corner_target=0;
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    g_app_param.corner_rearm_m=APP_CORNER_REARM_DEFAULT_CM/100.0f;
    g_app_param.tune_speed_mps=original_tune_speed;
    g_app_param.speed_limit_mps=original_speed_limit;
}
static void check_gyro_corners(void) {
    g_app_param.corner_rearm_m=.05f; /* Minimum allowed re-arm distance. */
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),.status=GYRO_READY,.angle_rad=.4f});
    tick(REQ_TRACK_START);
    assert(output.mode==RUN_TUNE_WAIT);
    tick_corner(-1,.4f);
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_target_radps<0);
    tick_corner(0,-.5f); /* The visual L disappears while still in the turn. */
    assert(output.omega_target_radps<0);
    tick_corner(-1,-1.1f);
    assert(output.omega_target_radps==0); /* 1.5 rad relative to this entry. */
    tick_corner(-1,-1.1f);
    assert(output.omega_target_radps==0); /* Same corner with no forward progress. */
    feedback.rolling_m[0]+=.06f;
    feedback.rolling_m[1]+=.06f;
    tick_corner(-1,-1.1f);
    assert(output.omega_target_radps<0); /* Next same-side corner re-arms after the 50 mm minimum. */
    tick_corner(0,-2.1f);
    assert(output.omega_target_radps<0);
    tick_corner(-1,-2.6f);
    assert(output.omega_target_radps==0);
    tick_corner(1,-2.6f);
    assert(output.omega_target_radps>0); /* An opposite corner can follow immediately. */
    tick_corner(0,-1.1f);
    assert(output.omega_target_radps==0);
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    g_app_param.corner_rearm_m=APP_CORNER_REARM_DEFAULT_CM/100.0f;
}
static void check_cached_turn(void) {
    float original_tune_speed=g_app_param.tune_speed_mps;
    float original_speed_limit=g_app_param.speed_limit_mps;
    g_app_param.tune_speed_mps=.30f;
    g_app_param.speed_limit_mps=.60f;
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    for (int dir=-1;dir<=1;dir+=2) {
        const float base=.8f;
        app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
            .status=GYRO_READY,.angle_rad=base});
        tick(REQ_TRACK_START);
        publish_tune_frame();
        motion.direction_rad=dir*1.0f;
        tick(0);
        assert(output.mode==RUN_TUNE_RUNNING);
        for (unsigned i=0;i<250;i++) {
            app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
                .status=GYRO_READY,.angle_rad=base});
            publish_tune_frame(); motion.direction_rad=dir*1.0f;
            tick(0);
        }

        const float angles[]={base,base+dir*.85f,base+dir*.99f,base+dir*.75f};
        for (unsigned i=0;i<sizeof angles/sizeof angles[0];i++) {
            app_control_publish_gyro(&(GyroMeasurement){.stamp_ms=board_time_ms(),
                .status=GYRO_READY,.angle_rad=angles[i]});
            publish_tune_frame(); motion.reused_path=true;
            tick(0);
            if (i<2) {
                assert(dir*output.omega_target_radps>0);
                assert(fabsf(output.targets.model_v_mps-.30f)<.01f);
            } else {
                /* Turn finished on reused frames: keep the last speed straight, never brake. */
                assert(fabsf(output.omega_target_radps)<1e-6f);
                assert(fabsf(output.targets.model_v_mps-.30f)<.01f);
                assert(duty[0]>0 && duty[1]>0);
            }
        }
        assert(output.vision_age_ms>0); /* Reused points did not refresh the real observation. */
        publish_lost_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && duty[0]>0 && duty[1]>0); /* Never stop on vision loss. */
        publish_lost_frame(); tick(0);
        assert(duty[0]>0 && duty[1]>0 && fabsf(output.targets.model_v_mps-.30f)<.01f);
        tick(REQ_HALT);
        assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    }
    float omega;
    assert(!gyro_cached_turn_step(1,0,-.20f,&omega));
    assert(!gyro_cached_turn_step(-1,0,.20f,&omega));
    assert(!gyro_cached_turn_step(1,0,NAN,&omega));
    /* Residual heading: keep turning while more than 2 degrees is left toward a 90 degree goal. */
    assert(gyro_cached_turn_step(1.57079633f,0,1.52f,&omega) && omega>0);
    assert(!gyro_cached_turn_step(1.57079633f,0,1.55f,&omega));
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    g_app_param.tune_speed_mps=original_tune_speed;
    g_app_param.speed_limit_mps=original_speed_limit;
}
static void check_continuous_start(void) {
    feedback.valid=true;
    app_control_camera_ready(true);
    g_app_param.tune_duration_s=APP_TUNE_MIN_S;
    float original_tune_speed=g_app_param.tune_speed_mps;
    g_app_param.tune_speed_mps=.18f;
    publish_tune_frame(); tick(REQ_TRACK_START);
    assert(output.mode==RUN_TUNE_WAIT && duty[0]==0 && duty[1]==0);
    publish_tune_frame(); tick(0);
    for (unsigned i=0;i<(unsigned)(APP_TUNE_MAX_S*1000)/APP_CONTROL_PERIOD_MS+1;i++) {
        publish_tune_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && output.reason==STOP_NONE && output.tune_remaining_ms==0);
    }
    assert(duty[0]>0 && duty[1]>0);
    feedback.speed_mps[0]=feedback.speed_mps[1]=.12f;
    motion.valid=false; tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.reason==STOP_NONE && duty[0]>0 && duty[1]>0);
    for (unsigned i=0;i<300;i++) {
        publish_lost_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && duty[0]>0 && duty[1]>0);
    }
    assert(fabsf(output.omega_target_radps)<1e-6f); /* Past soft timeout: straight, no steering. */
    assert(fabsf(output.targets.left_mps-.18f)<.01f && fabsf(output.targets.right_mps-.18f)<.01f);
    feedback.speed_mps[0]=feedback.speed_mps[1]=0; /* Stalled wheels: still no stop. */
    for (unsigned i=0;i<300;i++) {
        publish_lost_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && duty[0]>0 && duty[1]>0);
    }
    feedback.speed_mps[0]=feedback.speed_mps[1]=.18f;
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.reason==STOP_NONE);
    feedback.speed_mps[0]=feedback.speed_mps[1]=0; /* Later tests expect a standstill. */
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    g_app_param.tune_speed_mps=original_tune_speed;
}
static void check_tune(void) {
    feedback.valid=true;
    g_app_param.tune_duration_s=4.5f;
    g_app_param.tune_speed_mps=.65f;
    app_control_camera_ready(true);
    publish_tune_frame(); /* A valid frame from before the request cannot start the car. */
    tick(REQ_TRACK_TUNE);
    assert(!output.config_ok && output.mode==RUN_TUNE_WAIT && duty[0]==0 && duty[1]==0);
    tick(0);
    assert(output.mode==RUN_TUNE_WAIT && duty[0]==0 && duty[1]==0);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.tune_remaining_ms==4500);
    for (unsigned i=1;i<900;i++) {
        publish_tune_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING && output.targets.model_v_mps<=g_app_param.tune_speed_mps+.001f);
    }
    assert(output.targets.left_mps>output.targets.right_mps); /* right turn */
    assert(fabsf(output.targets.model_v_mps-g_app_param.tune_speed_mps)<.001f);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_STATIC_DEBUG && output.reason==STOP_TUNE_DONE && duty[0]==0 && duty[1]==0);
    tick(REQ_TRACK_TUNE); publish_tune_frame(); tick(0);
    uint32_t old_session=output.session_id;
    motion.valid=false; tick(0);
    assert(output.mode==RUN_TUNE_WAIT && output.reason==STOP_VISION && duty[0]==0 && duty[1]==0);
    assert(output.session_id!=old_session);
    publish_lost_frame(); tick(0);
    assert(duty[0]==0 && duty[1]==0); /* Timed tune retries from a standstill. */
    motion.session_id=old_session;
    motion.valid=true; tick(0);
    assert(output.mode==RUN_TUNE_WAIT); /* Ignore frames from the interrupted run. */
    feedback.speed_mps[0]=.1f;
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_WAIT && duty[0]==0 && duty[1]==0);
    feedback.speed_mps[0]=0;
    publish_tune_frame(); tick(0);
    for (unsigned i=0;i<5;i++) tick(0);
    assert(output.mode==RUN_TUNE_WAIT); /* Re-reading one frame cannot restart. */
    motion.valid=false; tick(0);
    for (unsigned i=1;i<APP_TUNE_RETRY_FRAMES;i++) {
        publish_tune_frame(); tick(0);
        assert(output.mode==RUN_TUNE_WAIT && duty[0]==0 && duty[1]==0);
    }
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.reason==STOP_NONE && output.tune_remaining_ms==4500);
    for (unsigned i=0;i<=APP_TUNE_FRAME_AGE_MS/5;i++) tick(0);
    assert(output.mode==RUN_TUNE_WAIT && output.reason==STOP_VISION && duty[0]==0 && duty[1]==0);
    for (unsigned i=1;i<APP_TUNE_RETRY_FRAMES;i++) { publish_tune_frame(); tick(0); }
    publish_tune_frame(); tick(REQ_HALT); /* Back wins on the frame that could restart. */
    assert(output.mode==RUN_STATIC_DEBUG && output.reason==STOP_LOCAL && duty[0]==0 && duty[1]==0);
    for (unsigned i=0;i<APP_TUNE_RETRY_FRAMES;i++) { publish_tune_frame(); tick(0); }
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
    tick(REQ_TRACK_TUNE);
    for (unsigned i=0;i<=APP_TUNE_WAIT_MS/5;i++) tick(0);
    assert(output.mode==RUN_TUNE_WAIT && output.reason==STOP_VISION);
    feedback.valid=false; tick(0);
    assert(output.mode==RUN_FAULT && output.reason==STOP_ENCODER && duty[0]==0 && duty[1]==0);
    feedback.valid=true;
    tick(REQ_RESET); tick(REQ_TRACK_TUNE); publish_tune_frame(); tick(0);
    g_app_param.speed_limit_mps=.25f;
    for (unsigned i=0;i<200;i++) {
        publish_tune_frame(); tick(0);
        assert(output.mode==RUN_TUNE_RUNNING);
        assert(output.targets.left_mps<=.251f && output.targets.right_mps<=.251f);
    }
    assert(output.targets.left_mps>.24f);
    tick(REQ_HALT);
    assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0 && duty[1]==0);
}
static void check_gyro(void) {
    app_gyro_init();
    g_app_param.flags |= APP_FLAG_GYRO_LOOP;
    tick(REQ_TRACK_TUNE);
    assert(output.mode==RUN_FAULT && output.reason==STOP_GYRO && duty[0]==0 && duty[1]==0);
    tick(REQ_RESET);
    for (unsigned i=1;i<=APP_GYRO_CAL_SAMPLES;i++) {
        app_gyro_poll(&output);
        app_gyro_poll(&output);
        tick(0);
        assert(output.gyro.calibration_samples==i && gyro_reads==i);
        assert(output.gyro.status==(i==APP_GYRO_CAL_SAMPLES ? GYRO_READY : GYRO_CALIBRATING));
    }
    gyro_raw=.02f+1.5707963268f;
    app_gyro_poll(&output); tick(0);
    app_gyro_zero_angle();
    for (unsigned i=0;i<200;i++) { app_gyro_poll(&output); tick(0); }
    assert(fabsf(output.gyro.rate_radps-1.5707963268f)<1e-5f);
    assert(fabsf(output.gyro.angle_rad-1.5707963268f)<1e-4f);
    g_app_param.flags |= APP_FLAG_GYRO_INVERT;
    app_gyro_poll(&output); tick(0);
    assert(output.gyro.rate_radps<0 && output.gyro.angle_rad<0);
    g_app_param.flags &= ~APP_FLAG_GYRO_INVERT;

    gyro_raw=.02f;
    app_gyro_poll(&output); tick(REQ_TRACK_TUNE);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_target_radps==-.4f);
    assert(output.omega_command_radps<output.omega_target_radps);
    unsigned reads_before=gyro_reads;
    for (unsigned i=0;i<=APP_GYRO_TIMEOUT_MS/5;i++) {
        publish_tune_frame(); tick(0);
    }
    assert(gyro_reads==reads_before); /* TIM6 never touches the bus. */
    assert(output.mode==RUN_FAULT && output.reason==STOP_GYRO && output.gyro.status==GYRO_STALE);
    assert(duty[0]==0 && duty[1]==0);

    tick(REQ_RESET); app_gyro_poll(&output); tick(REQ_TRACK_TUNE);
    publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING);
    gyro_result=-1;
    app_gyro_poll(&output); publish_tune_frame(); tick(0);
    assert(output.mode==RUN_FAULT && output.reason==STOP_GYRO && output.gyro.status==GYRO_ERROR);
    assert(duty[0]==0 && duty[1]==0);
    tick(REQ_RESET);
    g_app_param.flags &= ~APP_FLAG_GYRO_LOOP;
    tick(REQ_TRACK_TUNE); publish_tune_frame(); tick(0);
    assert(output.mode==RUN_TUNE_RUNNING && output.omega_command_radps==output.omega_target_radps);
    tick(REQ_HALT);

    float integral=0, command;
    for (unsigned i=0;i<1000;i++)
        assert(yaw_control_step(&integral,&g_app_param,1,0,.005f,false,&command));
    assert(integral==.5f);
    assert(yaw_control_step(&integral,&g_app_param,1,-20,.005f,false,&command) && command==3);
    assert(yaw_control_step(&integral,&g_app_param,0,1,.005f,true,&command) && integral<.5f);
    assert(!yaw_control_step(&integral,&g_app_param,0,NAN,.005f,false,&command));
    GyroEstimator estimator={0};
    assert(gyro_estimator_step(&estimator,.02f,.02f,1,true,0) && estimator.count==1);
    assert(gyro_estimator_step(&estimator,1,1,1,true,5) && estimator.count==0);
    assert(!gyro_estimator_step(&estimator,NAN,0,1,true,10));
}
int main(void) {
    param_defaults(&g_app_param);
    app_control_init();
    tick(REQ_RUN30); assert(output.mode==RUN_DUTY_DEBUG && fabsf(duty[0]-.3f)<1e-6f && duty[0]==duty[1]);
    tick(0); assert(output.mode==RUN_DUTY_DEBUG); /* no camera required */
    tick(REQ_HALT|REQ_RUN30); assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0); /* stop wins */
    tick(REQ_RUN5); assert(output.mode==RUN_DUTY_DEBUG);
    assert(fabsf(duty[0]-.05f)<1e-6f && duty[0]==duty[1]);
    tick(0); assert(fabsf(duty[0]-.05f)<1e-6f);
    tick(REQ_HALT|REQ_RUN5); assert(output.mode==RUN_STATIC_DEBUG && duty[0]==0);
    tick(REQ_SPEED_DEBUG); assert(output.mode==RUN_STATIC_DEBUG); /* no feedback/calibration */
    g_app_param.wheel_left_m=g_app_param.wheel_right_m=.06f;
    g_app_param.track_m=.15f; g_app_param.axle_m=.1f;
    g_app_param.counts_left=g_app_param.counts_right=100;
    g_app_param.calibration_mask=7; g_app_param.debug_speed_mps=.2f;
    feedback.valid=true;
    tick(REQ_SPEED_DEBUG); assert(output.mode==RUN_SPEED_DEBUG && output.targets.left_mps>0);
    for(unsigned i=0;i<200;i++)tick(0);
    assert(fabsf(output.targets.left_mps-.2f)<1e-5f && output.targets.left_mps==output.targets.right_mps);
    assert(duty[0]>0 && duty[0]<=g_app_param.duty_limit);
    feedback.valid=false; tick(0); assert(output.mode==RUN_FAULT && duty[0]==0);
    tick(REQ_RESET); assert(output.mode==RUN_STATIC_DEBUG);
    tick(REQ_RUN30); clock_us+=25000; tick(0); assert(output.mode==RUN_FAULT && duty[0]==0);
    tick(REQ_RESET); tick(REQ_RUN30); tick(REQ_HALT); assert(duty[0]==0 && output.targets.left_mps==0);
    check_continuous_start();
    check_tune();
    check_gyro_corners();
    check_corner_rearm();
    check_corner_rearm_same_frame();
    check_derived_corner_target();
    check_cached_turn();
    check_gyro();
    puts("PASS: continuous start, bounded line search, vision recovery and halt");
    puts("PASS: gyro corner assist through visual cue loss and consecutive same/opposite turns");
    puts("PASS: gyro calibration, rate and angle signs, zero, PI limits, timeout, error, bypass and foreground I2C");
    puts("PASS: track tune fresh start, steering, speed cap, timeout, stale/lost frame, feedback and halt; real control ISR open-loop30, speed PI target/ramp, guards, halt priority, timing fault");
    return 0;
}
