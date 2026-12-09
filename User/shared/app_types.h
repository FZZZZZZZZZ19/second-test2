#ifndef APP_TYPES_H
#define APP_TYPES_H
#include "app_config.h"
#include "vehicle_param.h"
#include <stdbool.h>
#include <stdint.h>
typedef enum { SIDE_LEFT, SIDE_RIGHT, SIDE_COUNT } SideId;
typedef enum {
    RUN_BOOT,
    RUN_STATIC_DEBUG,
    RUN_FAULT,
    RUN_DUTY_DEBUG,
    RUN_SPEED_DEBUG,
    RUN_TUNE_WAIT,    /* waiting for a fresh path before a run (start / track tune) */
    RUN_TUNE_RUNNING, /* following the path */
    RUN_REMOTE        /* teleop: wheel drives come straight from UART3 commands */
} RunMode;
typedef enum {
    STOP_NONE,
    STOP_LOCAL,
    STOP_VISION,
    STOP_ENCODER,
    STOP_NONFINITE,
    STOP_TIMING,
    STOP_TRACK,
    STOP_CONFIG,
    STOP_TUNE_DONE,
    STOP_GYRO
} StopReason;
typedef enum {
    REQ_NONE = 0,
    REQ_RESET = 1,
    REQ_HALT = 2,
    REQ_RUN30 = 4,
    REQ_SPEED_DEBUG = 8,
    REQ_RUN5 = 16,
    REQ_TRACK_TUNE = 32,
    REQ_TRACK_START = 64,
    REQ_REMOTE = 128
} AppRequest;
typedef struct {
    uint8_t x, y;
} VisionPoint;
typedef struct {
    const uint8_t *pixels;
    uint16_t width, height, stride;
    uint32_t frame_id, capture_ms;
} FrameView;
typedef struct {
    uint32_t stamp_ms;
    int32_t delta[2];
    int64_t count[2];
    float speed_mps[2], rolling_m[2];
    bool valid;
} SideFeedback;
typedef struct {
    float left_mps, right_mps, model_v_mps, model_omega_radps;
    bool limited;
} SideTargets;
/* What the main loop hands to the 5 ms control interrupt for one camera frame. */
typedef struct {
    uint32_t frame_id, capture_ms, session_id;
    float curvature_cmd;     /* pure-pursuit curvature, 1/m, right positive */
    float speed_target_mps;  /* planned speed for this path */
    float aim_dist_m;        /* distance to the aim point, for the gyro latency compensation */
    bool valid;              /* a fresh path was followed */
    bool reused_path;        /* the line was lost this frame; vision kept its last line */
    bool exit_kick;          /* vision entered element 4 (roundabout exit) in this frame: one-shot speed kick */
    bool element_known;      /* element_state below is valid for this frame */
    uint8_t element_state;   /* vision element of this frame; 0 = ordinary track */
} MotionRequest;
typedef enum { GYRO_WAIT, GYRO_CALIBRATING, GYRO_READY, GYRO_ERROR, GYRO_STALE } GyroStatus;
typedef struct {
    uint32_t stamp_ms, read_max_us;
    float rate_radps, angle_rad;
    uint16_t calibration_samples;
    GyroStatus status;
} GyroMeasurement;
typedef struct {
    uint32_t stamp_ms, session_id;
    RunMode mode;
    StopReason reason;
    SideFeedback feedback;
    SideTargets targets;
    float duty[2];
    uint32_t vision_age_ms, overruns, control_max_us;
    bool camera_ok;
    uint32_t tune_remaining_ms;
    GyroMeasurement gyro;
    float omega_target_radps, omega_command_radps;
    float curvature_cmd, speed_plan_mps; /* what the run is following, for the tune page */
    bool app_started;                    /* the run was started from the app (remote page START) */
    bool lost;                           /* running on the held arc: no fresh path */
} ControlSnapshot;
typedef struct {
    float integral, last_output;
} SpeedPiState;
typedef struct {
    float left, right, omega;
    float speed; /* common speed after the accel/decel ramp; not the wheel average once a wheel is held at 0 */
} MotionPlanState;
#endif
