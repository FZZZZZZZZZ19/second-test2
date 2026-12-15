#ifndef CONTROL_TUNING_H
#define CONTROL_TUNING_H
#include "vehicle_param.h"
#include "vehicle_calibration.h"

/* Compile-time defaults. A valid Flash record overrides them. */
static inline void control_param_defaults(AppParam *p) {
    p->wheel_left_m = CAL_WHEEL_LEFT_M;
    p->wheel_right_m = CAL_WHEEL_RIGHT_M;
    p->track_m = CAL_TRACK_M;
    p->counts_left = CAL_COUNTS_LEFT;
    p->counts_right = CAL_COUNTS_RIGHT;
    p->encoder_sign[0] = CAL_ENCODER_SIGN_LEFT;
    p->encoder_sign[1] = CAL_ENCODER_SIGN_RIGHT;
    p->ground_h0 = CAL_GROUND_H0;
    p->ground_h1 = CAL_GROUND_H1;
    p->ground_h2 = CAL_GROUND_H2;
    p->ground_h3 = CAL_GROUND_H3;
    p->ground_h4 = CAL_GROUND_H4;
    p->ground_h5 = CAL_GROUND_H5;
    p->ground_h6 = CAL_GROUND_H6;
    p->ground_h7 = CAL_GROUND_H7;
    /* Wheel speed loop. */
    p->encoder_tau_s = .025f;
    p->speed_kp = .2f;
    p->speed_ki = .4f;
    p->integral_limit = .2f;
    p->duty_limit = .25f;
    /* Speed plan: cruise cap, floor, lateral grip budget, accel/decel. brake_duty 0 = no reverse braking. */
    p->speed_max_mps = 1.0f;
    p->speed_min_mps = .4f;
    p->lat_accel_mps2 = 3.0f;
    p->accel_mps2 = 3.0f;
    p->decel_mps2 = 3.0f;
    /* Pure pursuit: aim = base + gain * speed along the path, capped by aim_max. */
    p->aim_base_m = .30f;
    p->aim_gain_s = .15f;
    p->aim_max_m = .80f;
    p->tune_duration_s = APP_TUNE_DEFAULT_S;
    p->yaw_kp = APP_YAW_KP_DEFAULT;
    p->yaw_ki = APP_YAW_KI_DEFAULT;
    /* Steering damping (derivative of the aim curvature) and near-aim recentering. */
    p->steer_kd_s = APP_STEER_KD_DEFAULT_S;
    p->recenter_gain = APP_RECENTER_DEFAULT;
    /* Vision: main line-search centre column and the roundabout 3/4 minimum hold. */
    p->vision_center_px = (float)(APP_WIDTH / 2);
    p->roundabout_hold_ms = 1000.0f;
    p->img_period_s = APP_IMG_PERIOD_DEFAULT_S;
    p->remote_duty = APP_REMOTE_DUTY_DEFAULT;
    p->turn_boost = APP_TURN_BOOST_DEFAULT;
    p->yaw_kd = APP_YAW_KD_DEFAULT;   /* share of max speed used as turning speed on sharp bends */
    p->inner_reverse = APP_INNER_REVERSE_DEFAULT;
    p->flags = APP_FLAG_UART3_9600;   /* 出厂 HC-06 是 9600；菜单里切到 115200 后清掉 */
}
#endif
