#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_VERSION "2.1.4"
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
#define APP_MAX_SPEED_MPS 8.0f   /* settable maximum: menu max/min speed, VOFA target, parameter validation, wheel-target cap */
/* A wheel speed above this is a measurement fault. Kept well above the settable maximum: noise or a corner's outer
 * wheel at 4.6-5 m/s must not invalidate the feedback (which also zeroed the steering look-ahead speed). */
#define APP_ENCODER_VALID_MAX_MPS (2.0f * APP_MAX_SPEED_MPS) /* tied to the settable maximum so they cannot collide again */
#define APP_KAPPA_MAX 30.0f        /* curvature ceiling, 1/m (r = 3.3 cm: effectively a pivot about the slow wheel) */
#define APP_YAW_SLEW_RADPS2 2000.0f /* effectively off: a hard turn needs its full turn rate at once */
/* Hard turns: the slow wheel stops and the fast wheel jumps to a high speed. */
#define APP_TURN_KAPPA_LO 3.0f     /* below this curvature the turn rate is v*kappa (follow the arc) */
#define APP_TURN_KAPPA_HI 8.0f     /* at and above it the turn rate uses the boosted turning speed */
#define APP_TURN_BOOST_DEFAULT 0.6f /* default of the adjustable turn boost: turning speed as a share of max speed */
#define APP_YAW_KD_DEFAULT 0.0f       /* yaw-loop derivative gain (lead on the rate error), off by default */
#define APP_YAW_KD_MAX 2.0f
#define APP_BRAKE_LEAD_DEFAULT 0.0f /* seconds of control/vision delay the brake plan must look ahead for */
#define APP_BRAKE_LEAD_MAX .5f
#define APP_CORNER_KAPPA 8.0f       /* path curvature that marks a right-angle corner (gentle bends < 6, right angles 10-16) */
#define APP_CORNER_MIN_DEFAULT 0.0f /* corner speed floor; 0 = same as min speed (behaviour before it existed) */
#define APP_INNER_REVERSE_DEFAULT 0.35f
#define APP_OUTER_MAX_DEFAULT 2.0f  /* 外轮最高速度（× 最大速度）；最大几何值 1.75，2.0 相当于不抑制，直行不受影响 */
#define APP_OUTER_MAX_MIN 0.2f
#define APP_OUTER_MAX_MAX 2.0f /* 内轮最多反向到外轮的多少倍；0 = 老行为（内轮停、外轮补） */
#define APP_YAW_D_TAU_S 0.020f        /* low-pass on the error derivative */
#define APP_YAW_D_MAX_RADPS2 200.0f   /* the derivative itself is clamped before the gain */
#define APP_IMG_PERIOD_DEFAULT_S 4.0f /* carried for record compatibility; no picture transfer on this branch */
#define APP_IMG_PERIOD_MIN_S 1.0f
#define APP_IMG_PERIOD_MAX_S 60.0f
#define APP_REMOTE_DUTY_DEFAULT .25f  /* carried for record compatibility; no remote mode on this branch */
#define APP_REMOTE_DUTY_MIN .05f
#define APP_TURN_OUTER_RATIO 1.5f  /* fast-wheel ceiling in a turn, as a multiple of max speed */
#define APP_TURN_LPF_S 0.040f      /* low-pass on the turn command; 15 ms left medium-frequency wobble */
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
/* Roundabout exit kick: when vision enters element 4 (roundabout exit) both wheel targets get this much extra
 * speed for a short moment, then drop straight back, to push the car out of the ring. */
#define APP_EXIT_KICK_ELEMENT 4u
#define APP_EXIT_KICK_MPS 0.5f
#define APP_EXIT_KICK_MS 150u
#define APP_LOST_HOLD_M 0.30f      /* keep the last arc this far, fading linearly to straight */
#define APP_LOST_HOLD_FULL_MS 40u  /* ...and also in time: full hold for this long after the last good frame */
#define APP_LOST_HOLD_FADE_MS 80u  /* ...then fading to straight over this long (a pivot covers little distance) */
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
