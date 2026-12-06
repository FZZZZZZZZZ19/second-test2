#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_VERSION "2.1.0"
/* Gyro (optional yaw-rate inner loop, off by default). */
#define APP_GYRO_PERIOD_MS 5u
#define APP_GYRO_TIMEOUT_MS 50u
#define APP_GYRO_CAL_SAMPLES 800u
#define APP_YAW_KP_DEFAULT .20f
#define APP_YAW_KI_DEFAULT .50f
#define APP_YAW_GAIN_MAX 20.0f
#define APP_YAW_CORR_MAX_RADPS 6.0f   /* yaw loop correction on top of the target, +-rad/s */
#define APP_YAW_INTEGRAL_MAX_RADPS 2.0f /* yaw loop integral limit, +-rad/s */
/* Speed and steering limits that are not worth a menu entry. */
#define APP_MAX_SPEED_MPS 5.0f
#define APP_KAPPA_MAX 30.0f        /* curvature ceiling, 1/m (r = 3.3 cm: effectively a pivot about the slow wheel) */
#define APP_YAW_SLEW_RADPS2 80.0f  /* shock protection only; pure pursuit is smooth */
/* Steering refinements around the pure-pursuit curvature. */
#define APP_STEER_KD_DEFAULT_S 0.03f   /* curvature derivative gain, seconds (AuTop-style PD, D part) */
#define APP_STEER_D_TAU_S 0.05f        /* low-pass time constant of the frame-to-frame derivative */
#define APP_STEER_D_GAP_MS 100u        /* a longer gap between fresh frames (line lost) restarts the derivative */
#define APP_RECENTER_DEFAULT 0.25f     /* blend of the near-aim curvature into the far-aim curvature */
#define APP_RECENTER_AIM_M 0.20f       /* near aim distance along the path for the recentering */
#define APP_LATENCY_MAX_ROT_RAD 1.0f   /* gyro latency compensation is skipped beyond this rotation */
/* Run start and vision loss. */
#define APP_TUNE_DEFAULT_S 10.0f
#define APP_TUNE_MIN_S 0.5f
#define APP_TUNE_MAX_S 30.0f
#define APP_TUNE_WAIT_MS 2000u
#define APP_TUNE_FRAME_AGE_MS 150u
#define APP_TUNE_RETRY_FRAMES 3u
#define APP_LOST_HOLD_M 0.30f      /* keep the last arc this far, fading linearly to straight */
#define APP_LOST_SPEED_RATIO 0.6f  /* lost-line speed relative to the last planned speed */
#define APP_LOST_SLOW_MS 100u      /* a loss shorter than this keeps the planned speed */
#define APP_LOST_STOP_MS 1500u     /* no fresh path for this long: stop and wait for the line */
#define APP_CONTROL_PERIOD_MS 5u
#define APP_WIDTH 188u
#define APP_HEIGHT 120u
#define APP_ENABLE_TFT 1
#define APP_ENABLE_PARAM_FLASH 1
#define APP_PARAM_RECORD_BYTES 256u
#define APP_PARAM_SLOT0 0x0803E000u
#define APP_PARAM_SLOT1 0x0803F000u
#endif
