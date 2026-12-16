#ifndef VEHICLE_PARAM_H
#define VEHICLE_PARAM_H
#include "app_config.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define APP_FLAG_SPEED_LPF_OFF (1u << 2)
#define APP_FLAG_GYRO_LOOP (1u << 3)
#define APP_FLAG_GYRO_INVERT (1u << 4)
/* The higher bits belong to the image-transfer build; this branch does not act on them but reads and
 * writes them so a Flash record written by either build keeps loading. */
#define APP_FLAG_IMG_TX (1u << 5)
#define APP_FLAG_UART3_9600 (1u << 6)
#define APP_FLAG_STATE_ONLY (1u << 7)
#define APP_FLAG_S2_ONLY (1u << 8)
#define APP_FLAG_MASK (APP_FLAG_SPEED_LPF_OFF | APP_FLAG_GYRO_LOOP | APP_FLAG_GYRO_INVERT | APP_FLAG_IMG_TX |\
                       APP_FLAG_UART3_9600 | APP_FLAG_STATE_ONLY | APP_FLAG_S2_ONLY)

/* All speed/distance values are SI units; gain outputs use duty 0..1. The order is the
 * Flash record order: append new fields at the end and bump PARAM_SCHEMA. */
#define APP_FLOAT_FIELDS(X)                                                                        \
    X(wheel_left_m) X(wheel_right_m) X(track_m) X(effective_track_m)                               \
    X(counts_left) X(counts_right) X(encoder_tau_s)                                                \
    X(speed_kp) X(speed_ki) X(ff_left) X(ff_right) X(integral_limit) X(duty_limit)                 \
    X(speed_max_mps) X(speed_min_mps) X(lat_accel_mps2) X(accel_mps2) X(decel_mps2)                \
    X(brake_duty)                                                                                  \
    X(aim_base_m) X(aim_gain_s) X(aim_max_m)                                                       \
    X(debug_speed_mps) X(tune_duration_s) X(yaw_kp) X(yaw_ki)                                      \
    X(ground_h0) X(ground_h1) X(ground_h2) X(ground_h3)                                            \
    X(ground_h4) X(ground_h5) X(ground_h6) X(ground_h7)                                            \
    X(steer_kd_s) X(recenter_gain)                                                                 \
    X(vision_center_px) X(roundabout_hold_ms)                                                      \
    X(img_period_s) X(remote_duty) X(turn_boost) X(yaw_kd) X(y_flip_gap_s) X(inner_reverse) X(outer_max) \
    X(final_smooth_win) X(opheim_tol) X(opheim_max_len) X(brake_lead_s) X(corner_min_mps)
typedef struct {
#define DECL_FIELD(n) float n;
    APP_FLOAT_FIELDS(DECL_FIELD)
#undef DECL_FIELD
    uint32_t flags; /* APP_FLAG_* */
    int8_t encoder_sign[2];
} AppParam;
void param_defaults(AppParam *p);
bool param_valid(const AppParam *p);    /* complete: usable for feedback and driving */
bool param_storable(const AppParam *p); /* geometry may still be zero (unmeasured) */
bool param_yaw_gain_valid(float gain);
float param_track(const AppParam *p);
bool param_encode(const AppParam *p, uint32_t sequence, uint8_t out[APP_PARAM_RECORD_BYTES]);
bool param_decode(const uint8_t data[APP_PARAM_RECORD_BYTES], AppParam *p, uint32_t *sequence);
bool param_store_load(AppParam *p);
bool param_store_save(const AppParam *p); /* static maintenance only */
#endif
