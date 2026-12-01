#ifndef VEHICLE_PARAM_H
#define VEHICLE_PARAM_H
#include "app_config.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define APP_FLAG_SPEED_LPF_OFF (1u << 2)
#define APP_FLAG_GYRO_LOOP (1u << 3)
#define APP_FLAG_GYRO_INVERT (1u << 4)

/* All speed/distance values are SI units; gain outputs use duty 0..1. */
#define APP_FLOAT_FIELDS(X)                                                                        \
    X(wheel_left_m)                                                                                \
    X(wheel_right_m)                                                                               \
    X(track_m)                                                                                     \
    X(effective_track_m)                                                                           \
    X(axle_m) X(counts_left) X(counts_right) X(encoder_tau_s) X(kp_left) X(ki_left) X(kp_right)    \
        X(ki_right) X(ff_left) X(ff_right) X(integral_limit) X(duty_limit) X(speed_limit_mps)      \
            X(accel_mps2) X(decel_mps2) X(inner_ratio) X(lateral_kp) X(lateral_kd) X(lateral_tau_s)   \
                X(center_x_px) X(speed_normal) X(speed_corner) X(speed_element) X(soft_timeout_ms) \
                    X(hard_timeout_ms) X(element_timeout_s) X(clear_distance_m)                    \
                        X(island_min_distance_m) X(island_min_turn_rad) X(camera_forward_m)        \
                            X(row_distance_near_m) X(row_distance_far_m) X(width_near_px)          \
                                X(width_far_px) X(row_jump_px) X(confirm_ms) X(release_ms) \
    X(ground_h0) X(ground_h1) X(ground_h2) X(ground_h3) X(ground_h4) X(ground_h5) X(ground_h6) X(ground_h7) X(debug_speed_mps) X(body_length_m) X(body_width_m) X(tune_speed_mps) X(tune_duration_s)
typedef struct {
#define DECL_FIELD(n) float n;
    APP_FLOAT_FIELDS(DECL_FIELD)
#undef DECL_FIELD
    float heading_gain_per_s; /* Stored separately from the legacy float payload. */
    float turn_preview_px; /* Integer-valued radius in the original camera image. */
    float corner_rearm_m; /* Integer centimetres: distance after a same-side corner before it can re-trigger. */
    float yaw_kp, yaw_ki;
    uint32_t calibration_mask;
    uint32_t flags; /* bits 0-1: race/capture validation; bits 2-4: see APP_FLAG_* */
    uint8_t threshold;
    int8_t encoder_sign[2];
} AppParam;
void param_defaults(AppParam *p);
bool param_valid(const AppParam *p);
bool param_storable(const AppParam *p);
bool param_yaw_gain_valid(float gain);
bool param_can_arm(const AppParam *p, bool full_race);
float param_track(const AppParam *p);
bool param_encode(const AppParam *p, uint32_t sequence, uint8_t out[APP_PARAM_RECORD_BYTES]);
bool param_decode(const uint8_t data[APP_PARAM_RECORD_BYTES], AppParam *p, uint32_t *sequence);
bool param_store_load(AppParam *p);
bool param_store_save(const AppParam *p); /* static maintenance only */
#endif
