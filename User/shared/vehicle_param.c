/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "control_tuning.h"
#include "core_math.h"
#include <math.h>
#include <string.h>
#define PARAM_COUNT(n) +1
enum { PARAM_FLOAT_COUNT = 0 APP_FLOAT_FIELDS(PARAM_COUNT) };
#undef PARAM_COUNT
_Static_assert(32 + 4 * PARAM_FLOAT_COUNT <= 248, "parameter payload exceeds record");
_Static_assert(PARAM_FLOAT_COUNT <= UINT8_MAX, "float count fits in one byte");
/* Schema 20 is the first record layout of the pure-pursuit firmware; schema 21 appends steer_kd_s and
 * recenter_gain; schema 22 appends vision_center_px and roundabout_hold_ms. Each new schema still
 * reads the immediately previous one, so the record written by the previous firmware keeps working.
 * Schema 17 (V1.8.x) is still read once so that measured geometry, camera calibration and
 * wheel-speed tuning survive. */
/* Schema 23..26 are the image-transfer branch's layouts (42 floats). Schema 27 appends
 * y_flip_gap_s (the Y direction flip interval); schema 28/29 append inner_reverse/outer_max;
 * schema 30 appends the final_line smoothing/Opheim fields. The image-transfer firmware only
 * reads up to schema 26, so a record written here is rejected there (it keeps its defaults).
 * Older records still load here. */
/* Schema 32 (corner_min, removed) is still read: its 49 common floats are kept, the extra one ignored. */
enum { PARAM_SCHEMA = 31, SCHEMA_32 = 32, SCHEMA_30 = 30, SCHEMA_29 = 29, SCHEMA_28 = 28, SCHEMA_27 = 27, SCHEMA_26 = 26, SCHEMA_25 = 25,
       SCHEMA_24 = 24, SCHEMA_23 = 23, SCHEMA_22 = 22, SCHEMA_21 = 21, FLOATS_32 = 50, FLOATS_30 = 48, FLOATS_29 = 45, FLOATS_28 = 44,
       FLOATS_27 = 43, FLOATS_26 = 42, FLOATS_25 = 41, FLOATS_24 = 40, FLOATS_23 = 39, FLOATS_22 = 38,
       FLOATS_21 = 36, LEGACY_SCHEMA = 17 };
_Static_assert(PARAM_FLOAT_COUNT == FLOATS_30 + 1, "schema 31 appends exactly one float over schema 30");
void param_defaults(AppParam *p) {
    memset(p, 0, sizeof(*p));
    control_param_defaults(p);
}
bool param_yaw_gain_valid(float gain) {
    return isfinite(gain) && gain >= 0 && gain <= APP_YAW_GAIN_MAX;
}
static bool zero_or(float v, float lo, float hi, bool allow_missing) {
    return (allow_missing && v == 0) || (v >= lo && v <= hi);
}
static bool validate_param(const AppParam *p, bool allow_missing) {
    if (!p)
        return false;
#define CHECK_FINITE(n)                                                                            \
    if (!isfinite(p->n))                                                                           \
        return false;
    APP_FLOAT_FIELDS(CHECK_FINITE)
#undef CHECK_FINITE
    if (!zero_or(p->wheel_left_m, .01f, .3f, allow_missing) ||
        !zero_or(p->wheel_right_m, .01f, .3f, allow_missing) ||
        !zero_or(p->track_m, .03f, .6f, allow_missing) ||
        !zero_or(p->counts_left, 1, 1000000, allow_missing) ||
        !zero_or(p->counts_right, 1, 1000000, allow_missing))
        return false;
    if (p->effective_track_m != 0 && (p->effective_track_m < .03f || p->effective_track_m > 1.5f))
        return false;
    if (p->encoder_tau_s < 0 || p->encoder_tau_s > 1 || p->integral_limit < 0 ||
        p->integral_limit > 1)
        return false;
    if (p->speed_kp < 0 || p->speed_ki < 0 || p->ff_left < 0 || p->ff_right < 0)
        return false;
    if (p->duty_limit <= 0 || p->duty_limit > .8f || p->brake_duty < 0 || p->brake_duty > .8f)
        return false;
    if (p->speed_max_mps <= 0 || p->speed_max_mps > APP_MAX_SPEED_MPS || p->speed_min_mps <= 0 ||
        p->speed_min_mps > p->speed_max_mps)
        return false;
    if (p->lat_accel_mps2 < .2f || p->lat_accel_mps2 > 20 || p->accel_mps2 <= 0 ||
        p->accel_mps2 > 20 || p->decel_mps2 <= 0 || p->decel_mps2 > 20)
        return false;
    if (p->aim_base_m < .1f || p->aim_base_m > 1.5f || p->aim_gain_s < 0 || p->aim_gain_s > 1 ||
        p->aim_max_m < p->aim_base_m || p->aim_max_m > 2)
        return false;
    if (p->debug_speed_mps < 0 || p->debug_speed_mps > APP_MAX_SPEED_MPS ||
        p->tune_duration_s < APP_TUNE_MIN_S || p->tune_duration_s > APP_TUNE_MAX_S)
        return false;
    if (!param_yaw_gain_valid(p->yaw_kp) || !param_yaw_gain_valid(p->yaw_ki))
        return false;
    if (p->steer_kd_s < 0 || p->steer_kd_s > .5f || p->recenter_gain < 0 || p->recenter_gain > 1)
        return false;
    if (p->vision_center_px < 0 || p->vision_center_px > (float)(APP_WIDTH - 1) ||
        p->roundabout_hold_ms < 0 || p->roundabout_hold_ms > 5000)
        return false;
    if (p->y_flip_gap_s < 0 || p->y_flip_gap_s > 600)
        return false;
    if (p->img_period_s < APP_IMG_PERIOD_MIN_S || p->img_period_s > APP_IMG_PERIOD_MAX_S ||
        p->remote_duty < APP_REMOTE_DUTY_MIN || p->remote_duty > .8f)
        return false;
    if (p->turn_boost < 0 || p->turn_boost > 1)
        return false;
    if (p->yaw_kd < 0 || p->yaw_kd > APP_YAW_KD_MAX)
        return false;
    if (p->brake_lead_s < 0 || p->brake_lead_s > APP_BRAKE_LEAD_MAX)
        return false;
    if (p->inner_reverse < 0 || p->inner_reverse > 1)
        return false;
    if (p->outer_max < APP_OUTER_MAX_MIN || p->outer_max > APP_OUTER_MAX_MAX)
        return false;
    if (p->final_smooth_win < 0 || p->final_smooth_win > 21)
        return false;
    if (p->opheim_tol < 0 || p->opheim_tol > 50)
        return false;
    if (p->opheim_max_len < 0 || p->opheim_max_len > 200)
        return false;
    if (p->flags & ~APP_FLAG_MASK)
        return false;
    return (p->encoder_sign[0] == 1 || p->encoder_sign[0] == -1) &&
           (p->encoder_sign[1] == 1 || p->encoder_sign[1] == -1);
}
bool param_valid(const AppParam *p) { return validate_param(p, false); }
/* Zero unmeasured geometry may be saved, but remains invalid for feedback and driving. */
bool param_storable(const AppParam *p) { return validate_param(p, true); }
float param_track(const AppParam *p) {
    return p->effective_track_m > 0 ? p->effective_track_m : p->track_m;
}
static void put32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; i++)
        p[i] = (uint8_t)(v >> (8 * i));
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static float getf(const uint8_t *p) {
    uint32_t bits = get32(p);
    float v;
    memcpy(&v, &bits, 4);
    return v;
}
bool param_encode(const AppParam *p, uint32_t seq, uint8_t out[APP_PARAM_RECORD_BYTES]) {
    if (!param_storable(p) || !out)
        return false;
    _Static_assert(sizeof(float) == 4, "IEEE float32 required");
    memset(out, 0xff, APP_PARAM_RECORD_BYTES);
    put32(out, 0x53545631u);
    put32(out + 4, PARAM_SCHEMA);
    put32(out + 8, seq);
    put32(out + 12, PARAM_FLOAT_COUNT);
    put32(out + 16, p->flags);
    put32(out + 20, (p->encoder_sign[0] < 0 ? 1u : 0u) | (p->encoder_sign[1] < 0 ? 2u : 0u));
    put32(out + 24, 0);
    put32(out + 28, 0);
    unsigned offset = 32;
#define ENCODE(nm)                                                                                 \
    {                                                                                              \
        uint32_t bits;                                                                             \
        memcpy(&bits, &p->nm, 4);                                                                  \
        put32(out + offset, bits);                                                                 \
        offset += 4;                                                                               \
    }
    APP_FLOAT_FIELDS(ENCODE)
#undef ENCODE
    put32(out + 248, app_crc32(out, 248));
    put32(out + 252, 0x434F4D54u);
    return true;
}
/* Schema 17 float order, kept only to read the previous firmware's record. */
#define LEGACY_FIELDS(X)                                                                           \
    X(wheel_left_m) X(wheel_right_m) X(track_m) X(effective_track_m) X(axle_m)                     \
    X(counts_left) X(counts_right) X(encoder_tau_s) X(kp_left) X(ki_left) X(kp_right)              \
    X(ki_right) X(ff_left) X(ff_right) X(integral_limit) X(duty_limit) X(speed_limit_mps)          \
    X(accel_mps2) X(decel_mps2) X(inner_ratio) X(lateral_kp) X(lateral_kd) X(lateral_tau_s)        \
    X(center_x_px) X(speed_normal) X(speed_corner) X(speed_element) X(soft_timeout_ms)             \
    X(hard_timeout_ms) X(element_timeout_s) X(clear_distance_m) X(island_min_distance_m)           \
    X(island_min_turn_rad) X(camera_forward_m) X(row_distance_near_m) X(row_distance_far_m)        \
    X(width_near_px) X(width_far_px) X(row_jump_px) X(confirm_ms) X(release_ms)                    \
    X(ground_h0) X(ground_h1) X(ground_h2) X(ground_h3) X(ground_h4) X(ground_h5) X(ground_h6)     \
    X(ground_h7) X(debug_speed_mps) X(body_length_m) X(body_width_m) X(tune_speed_mps)             \
    X(tune_duration_s)
static bool decode_legacy(const uint8_t in[APP_PARAM_RECORD_BYTES], AppParam *out) {
    struct {
#define LEGACY_DECL(n) float n;
        LEGACY_FIELDS(LEGACY_DECL)
#undef LEGACY_DECL
    } l;
    unsigned offset = 32, n = 1; /* the count also covers the heading-gain word at +28 */
#define LEGACY_READ(nm)                                                                            \
    l.nm = getf(in + offset);                                                                      \
    offset += 4;                                                                                   \
    n++;
    LEGACY_FIELDS(LEGACY_READ)
#undef LEGACY_READ
    uint32_t count = get32(in + 12);
    if (offset > 248 || (count & 0xffu) != n)
        return false;
    uint32_t meta = get32(in + 24);
    uint32_t signs = (meta >> 8) & 0xffu;
    if (signs > 3)
        return false;
    AppParam c;
    param_defaults(&c);
    c.wheel_left_m = l.wheel_left_m;
    c.wheel_right_m = l.wheel_right_m;
    c.track_m = l.track_m;
    c.effective_track_m = l.effective_track_m;
    c.counts_left = l.counts_left;
    c.counts_right = l.counts_right;
    c.encoder_tau_s = l.encoder_tau_s;
    c.speed_kp = .5f * (l.kp_left + l.kp_right);
    c.speed_ki = .5f * (l.ki_left + l.ki_right);
    c.ff_left = l.ff_left;
    c.ff_right = l.ff_right;
    c.integral_limit = l.integral_limit;
    c.duty_limit = l.duty_limit;
    c.accel_mps2 = l.accel_mps2;
    c.debug_speed_mps = l.debug_speed_mps;
    c.tune_duration_s = l.tune_duration_s;
    c.speed_max_mps = l.tune_speed_mps;
    if (c.speed_min_mps > c.speed_max_mps)
        c.speed_min_mps = c.speed_max_mps;
    c.yaw_kp = (float)((count >> 8) & 0xffu) / 100;
    c.yaw_ki = (float)((count >> 16) & 0xffu) / 100;
    c.ground_h0 = l.ground_h0; c.ground_h1 = l.ground_h1; c.ground_h2 = l.ground_h2;
    c.ground_h3 = l.ground_h3; c.ground_h4 = l.ground_h4; c.ground_h5 = l.ground_h5;
    c.ground_h6 = l.ground_h6; c.ground_h7 = l.ground_h7;
    c.flags = get32(in + 20) & APP_FLAG_MASK;
    c.encoder_sign[0] = (signs & 1) ? -1 : 1;
    c.encoder_sign[1] = (signs & 2) ? -1 : 1;
    if (!param_storable(&c))
        return false;
    *out = c;
    return true;
}
bool param_decode(const uint8_t in[APP_PARAM_RECORD_BYTES], AppParam *p, uint32_t *seq) {
    if (!in || !p || !seq || get32(in) != 0x53545631u ||
        get32(in + 252) != 0x434F4D54u || get32(in + 248) != app_crc32(in, 248))
        return false;
    uint32_t schema = get32(in + 4);
    AppParam candidate;
    if (schema == LEGACY_SCHEMA) {
        if (!decode_legacy(in, &candidate))
            return false;
    } else if (schema == SCHEMA_32 || schema == PARAM_SCHEMA || schema == SCHEMA_30 || schema == SCHEMA_29 ||
               schema == SCHEMA_28 ||
               schema == SCHEMA_27 ||
               schema == SCHEMA_26 || schema == SCHEMA_25 || schema == SCHEMA_24 || schema == SCHEMA_23 ||
               schema == SCHEMA_22 || schema == SCHEMA_21) {
        const unsigned stored = schema == PARAM_SCHEMA ? PARAM_FLOAT_COUNT :
                                schema == SCHEMA_32 ? FLOATS_32 :
                                schema == SCHEMA_30 ? FLOATS_30 :
                                schema == SCHEMA_29 ? FLOATS_29 :
                                schema == SCHEMA_28 ? FLOATS_28 :
                                schema == SCHEMA_27 ? FLOATS_27 :
                                schema == SCHEMA_26 ? FLOATS_26 :
                                schema == SCHEMA_25 ? FLOATS_25 :
                                schema == SCHEMA_24 ? FLOATS_24 :
                                schema == SCHEMA_23 ? FLOATS_23 :
                                schema == SCHEMA_22 ? FLOATS_22 : FLOATS_21;
        if (get32(in + 12) != stored)
            return false;
        param_defaults(&candidate); /* floats the record does not carry keep their defaults */
        unsigned offset = 32, index = 0;
#define DECODE(nm)                                                                                 \
    if (index++ < stored) {                                                                        \
        candidate.nm = getf(in + offset);                                                          \
        offset += 4;                                                                               \
    }
        APP_FLOAT_FIELDS(DECODE)
#undef DECODE
        uint32_t signs = get32(in + 20);
        if (signs > 3)
            return false;
        candidate.flags = get32(in + 16);
        candidate.encoder_sign[0] = (signs & 1) ? -1 : 1;
        candidate.encoder_sign[1] = (signs & 2) ? -1 : 1;
        if (!param_storable(&candidate))
            return false;
    } else
        return false;
    *p = candidate;
    *seq = get32(in + 8);
    return true;
}
