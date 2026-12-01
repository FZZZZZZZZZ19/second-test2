#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_VERSION "2.0.0"
/* Gyro (optional yaw-rate inner loop, off by default). */
#define APP_GYRO_PERIOD_MS 5u
#define APP_GYRO_TIMEOUT_MS 50u
#define APP_GYRO_CAL_SAMPLES 800u
#define APP_YAW_KP_DEFAULT .20f
#define APP_YAW_KI_DEFAULT .50f
#define APP_YAW_GAIN_MAX 2.50f
/* Speed and steering limits that are not worth a menu entry. */
#define APP_MAX_SPEED_MPS 5.0f
#define APP_INNER_RATIO 0.10f      /* slowest wheel keeps at least this share of the common speed */
#define APP_YAW_SLEW_RADPS2 80.0f  /* shock protection only; pure pursuit is smooth */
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
