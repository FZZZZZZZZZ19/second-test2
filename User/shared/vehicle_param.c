/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "control_tuning.h"
#include "core_math.h"
#include "vision_tuning.h"
#include "vehicle_calibration.h"
#include <math.h>
#include <string.h>
#define PARAM_COUNT(n) +1
enum { PARAM_FLOAT_COUNT = 0 APP_FLOAT_FIELDS(PARAM_COUNT) };
#undef PARAM_COUNT
_Static_assert(32 + 4 * PARAM_FLOAT_COUNT <= 248, "parameter payload exceeds record");
enum { HEADING_GAIN_SCHEMA = 14, TURN_PREVIEW_SCHEMA = 15, YAW_GAIN_SCHEMA = 16, CORNER_REARM_SCHEMA = 17, PARAM_SCHEMA = 17 };
_Static_assert(APP_TURN_PREVIEW_MAX_PX <= UINT8_MAX, "turn preview fits in one byte");
_Static_assert(APP_CORNER_REARM_MAX_CM <= UINT8_MAX, "corner rearm fits in one byte");
_Static_assert(PARAM_FLOAT_COUNT + 1 <= UINT8_MAX, "float count fits in one byte");
void param_defaults(AppParam *p) {
    memset(p, 0, sizeof(*p));
    vision_param_defaults(p);
    control_param_defaults(p);
    p->corner_rearm_m = APP_CORNER_REARM_DEFAULT_CM / 100.0f;
}
bool param_yaw_gain_valid(float gain) {
    if (!isfinite(gain) || gain < 0 || gain > APP_YAW_GAIN_MAX)
        return false;
    float hundredths = gain * 100;
    return fabsf(hundredths - roundf(hundredths)) < .0001f;
}
static bool validate_param(const AppParam *p, bool allow_missing) {
    if (!p)
        return false;
#define CHECK_FINITE(n)                                                                            \
    if (!isfinite(p->n))                                                                           \
        return false;
    APP_FLOAT_FIELDS(CHECK_FINITE)
#undef CHECK_FINITE
    if (!isfinite(p->heading_gain_per_s) || p->heading_gain_per_s < 0 ||
        p->heading_gain_per_s > APP_HEADING_GAIN_MAX)
        return false;
    if (!isfinite(p->turn_preview_px) || p->turn_preview_px < APP_TURN_PREVIEW_MIN_PX ||
        p->turn_preview_px > APP_TURN_PREVIEW_MAX_PX || floorf(p->turn_preview_px) != p->turn_preview_px)
        return false;
    if (!param_yaw_gain_valid(p->yaw_kp) || !param_yaw_gain_valid(p->yaw_ki))
        return false;
    if (!isfinite(p->corner_rearm_m) || p->corner_rearm_m < APP_CORNER_REARM_MIN_CM / 100.0f - 1e-6f ||
        p->corner_rearm_m > APP_CORNER_REARM_MAX_CM / 100.0f + 1e-6f ||
        fabsf(p->corner_rearm_m * 100 - roundf(p->corner_rearm_m * 100)) > .001f)
        return false;
    if ((!allow_missing || p->wheel_left_m != 0) && (p->wheel_left_m < .01f || p->wheel_left_m > .3f)) return false;
    if ((!allow_missing || p->wheel_right_m != 0) && (p->wheel_right_m < .01f || p->wheel_right_m > .3f)) return false;
    if ((!allow_missing || p->track_m != 0) && (p->track_m < .03f || p->track_m > .6f)) return false;
    if ((!allow_missing || p->axle_m != 0) && (p->axle_m < .01f || p->axle_m > .6f)) return false;
    if (p->effective_track_m != 0 && (p->effective_track_m < .03f || p->effective_track_m > 1.5f))
        return false;
    if ((!allow_missing || p->counts_left != 0) && (p->counts_left < 1 || p->counts_left > 1000000)) return false;
    if ((!allow_missing || p->counts_right != 0) && (p->counts_right < 1 || p->counts_right > 1000000)) return false;
    if (p->body_length_m < 0 || p->body_length_m > 3 || p->body_width_m < 0 || p->body_width_m > 2) return false;
    if (p->encoder_tau_s < 0 || p->encoder_tau_s > 1 || p->integral_limit < 0 ||
        p->integral_limit > 1)
        return false;
    if (p->kp_left < 0 || p->kp_right < 0 || p->ki_left < 0 || p->ki_right < 0 || p->ff_left < 0 ||
        p->ff_right < 0)
        return false;
    if (p->duty_limit <= 0 || p->duty_limit > .8f || p->speed_limit_mps <= 0 ||
        p->speed_limit_mps > APP_MAX_SPEED_MPS)
        return false;
    if (p->accel_mps2 <= 0 || p->decel_mps2 <= 0 || p->inner_ratio < 0 || p->inner_ratio >= 1)
        return false;
    if (p->lateral_kp < 0 || p->lateral_kd < 0 || p->lateral_tau_s < 0 || p->center_x_px < 0 ||
        p->center_x_px >= APP_WIDTH)
        return false;
    if (p->debug_speed_mps < 0 || p->debug_speed_mps > APP_MAX_SPEED_MPS ||
        p->tune_speed_mps <= 0 || p->tune_speed_mps > APP_MAX_SPEED_MPS ||
        p->tune_duration_s < APP_TUNE_MIN_S || p->tune_duration_s > APP_TUNE_MAX_S)
        return false;
    if (p->speed_normal < 0 || p->speed_corner < 0 || p->speed_element < 0 ||
        p->speed_normal > APP_MAX_SPEED_MPS || p->speed_corner > APP_MAX_SPEED_MPS ||
        p->speed_element > APP_MAX_SPEED_MPS)
        return false;
    if (p->soft_timeout_ms < 20 || p->hard_timeout_ms <= p->soft_timeout_ms ||
        p->hard_timeout_ms > 2000)
        return false;
    if (p->confirm_ms < 20 || p->release_ms < 20 || p->element_timeout_s < 1 ||
        p->element_timeout_s > 120)
        return false;
    if (p->clear_distance_m < 0 || p->clear_distance_m > 1 || p->island_min_distance_m <= 0 ||
        p->island_min_turn_rad < 3 || p->island_min_turn_rad > 10)
        return false;
    if (p->row_jump_px < 1 || p->row_jump_px > APP_WIDTH || p->width_near_px < 1 ||
        p->width_far_px < 1 || p->width_near_px > APP_WIDTH || p->width_far_px > APP_WIDTH)
        return false;
    return (p->encoder_sign[0] == 1 || p->encoder_sign[0] == -1) &&
           (p->encoder_sign[1] == 1 || p->encoder_sign[1] == -1);
}
bool param_valid(const AppParam *p) { return validate_param(p, false); }
/* Zero unmeasured geometry may be saved, but remains invalid for feedback/arming. */
bool param_storable(const AppParam *p) { return validate_param(p, true); }
bool param_can_arm(const AppParam *p, bool race) {
    return param_valid(p) && p->row_distance_near_m > 0 &&
           p->row_distance_far_m > p->row_distance_near_m &&
           ((p->calibration_mask & APP_CAL_REQUIRED) == APP_CAL_REQUIRED) &&
           ((p->flags & 2u) != 0) && (!race || (p->flags & 1u));
}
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
bool param_encode(const AppParam *p, uint32_t seq, uint8_t out[APP_PARAM_RECORD_BYTES]) {
    if (!param_storable(p) || !out)
        return false;
    _Static_assert(sizeof(float) == 4, "IEEE float32 required");
    memset(out, 0xff, APP_PARAM_RECORD_BYTES);
    put32(out, 0x53545631u);
    put32(out + 4, PARAM_SCHEMA);
    put32(out + 8, seq);
    put32(out + 16, p->calibration_mask);
    put32(out + 20, p->flags);
    uint32_t signs = (p->encoder_sign[0] < 0 ? 1u : 0u) | (p->encoder_sign[1] < 0 ? 2u : 0u);
    /* Reuse the packed metadata word without moving the legacy float payload. */
    put32(out + 24, p->threshold | (signs << 8) | ((uint32_t)p->turn_preview_px << 16));
    uint32_t heading_bits;
    memcpy(&heading_bits, &p->heading_gain_per_s, sizeof heading_bits);
    put32(out + 28, heading_bits);
    unsigned offset = 32, n = 1;
#define ENCODE(nm)                                                                                 \
    {                                                                                              \
        uint32_t bits;                                                                             \
        memcpy(&bits, &p->nm, 4);                                                                  \
        put32(out + offset, bits);                                                                 \
        offset += 4;                                                                               \
        n++;                                                                                       \
    }
    APP_FLOAT_FIELDS(ENCODE)
#undef ENCODE
    if (offset > 248)
        return false;
    /* Lower byte remains the float count. Gains occupy the next two bytes, in hundredths. */
    put32(out + 12, n | ((uint32_t)roundf(p->yaw_kp * 100) << 8) |
                    ((uint32_t)roundf(p->yaw_ki * 100) << 16) |
                    ((uint32_t)roundf(p->corner_rearm_m * 100) << 24));
    put32(out + 248, app_crc32(out, 248));
    put32(out + 252, 0x434F4D54u);
    return true;
}
static void load_full_frame_calibration(AppParam *p) {
    /* Older records may contain coefficients entered for the LCD crop. */
    p->ground_h0=CAL_GROUND_H0; p->ground_h1=CAL_GROUND_H1;
    p->ground_h2=CAL_GROUND_H2; p->ground_h3=CAL_GROUND_H3;
    p->ground_h4=CAL_GROUND_H4; p->ground_h5=CAL_GROUND_H5;
    p->ground_h6=CAL_GROUND_H6; p->ground_h7=CAL_GROUND_H7;
}
bool param_decode(const uint8_t in[APP_PARAM_RECORD_BYTES], AppParam *p, uint32_t *seq) {
    if (!in || !p || !seq || get32(in) != 0x53545631u ||
        get32(in + 252) != 0x434F4D54u || get32(in + 248) != app_crc32(in, 248))
        return false;
    uint32_t schema = get32(in + 4);
    if (schema != 2 && (schema < 4 || schema > PARAM_SCHEMA))
        return false;
    AppParam candidate;
    memset(&candidate, 0, sizeof(candidate));
    unsigned offset = 32, n = 0;
#define DECODE(nm)                                                                                 \
    {                                                                                              \
        uint32_t bits = get32(in + offset);                                                        \
        memcpy(&candidate.nm, &bits, 4);                                                           \
        offset += 4;                                                                               \
        n++;                                                                                       \
    }
    APP_FLOAT_FIELDS(DECODE)
#undef DECODE
    uint32_t threshold = get32(in + 24);
    uint32_t signs = get32(in + 28);
    uint32_t count = get32(in + 12);
    candidate.heading_gain_per_s = APP_HEADING_GAIN_DEFAULT;
    candidate.turn_preview_px = APP_TURN_PREVIEW_DEFAULT_PX;
    candidate.corner_rearm_m = APP_CORNER_REARM_DEFAULT_CM / 100.0f;
    if (schema >= YAW_GAIN_SCHEMA) {
        if (schema < CORNER_REARM_SCHEMA && (count >> 24))
            return false;
        candidate.yaw_kp = (float)((count >> 8) & 0xffu) / 100;
        candidate.yaw_ki = (float)((count >> 16) & 0xffu) / 100;
        if (schema >= CORNER_REARM_SCHEMA)
            candidate.corner_rearm_m = (float)(count >> 24) / 100;
        count &= 0xffu;
    } else {
        candidate.yaw_kp = APP_YAW_KP_DEFAULT;
        candidate.yaw_ki = APP_YAW_KI_DEFAULT;
    }
    if (schema >= TURN_PREVIEW_SCHEMA) {
        candidate.turn_preview_px = (float)(threshold >> 16);
        threshold &= 0xffffu;
    }
    if (schema >= HEADING_GAIN_SCHEMA) {
        memcpy(&candidate.heading_gain_per_s, &signs, sizeof signs);
        signs = threshold >> 8;
        threshold &= 0xffu;
        n++;
    }
    if (schema < 13) {
        candidate.tune_duration_s = APP_TUNE_DEFAULT_S;
        n--;
    }
    if (schema < 12) {
        candidate.tune_speed_mps = APP_TUNE_SPEED_DEFAULT_MPS;
        n--;
    }
    if (schema < 5) {
        candidate.body_length_m = candidate.body_width_m = 0; n-=2;
    }
    if (schema == 2) {
        candidate.debug_speed_mps = 0; n--;
    }
    if (count != n || threshold > 255 || signs > 3)
        return false;
    candidate.calibration_mask = get32(in + 16);
    candidate.flags = get32(in + 20);
    if (schema < PARAM_SCHEMA)
        candidate.flags &= ~(APP_FLAG_GYRO_LOOP | APP_FLAG_GYRO_INVERT);
    candidate.threshold = (uint8_t)threshold;
    candidate.encoder_sign[0] = (signs & 1) ? -1 : 1;
    candidate.encoder_sign[1] = (signs & 2) ? -1 : 1;
    if (schema == 6) {
        if (!isfinite(candidate.center_x_px) || candidate.center_x_px < 0 ||
            candidate.center_x_px >= 128)
            return false;
        candidate.center_x_px += 30; /* LCD crop origin in the native frame. */
    }
    if (schema < 7)
        load_full_frame_calibration(&candidate);
    if (schema < 10) {
        candidate.encoder_sign[0] = CAL_ENCODER_SIGN_LEFT;
        candidate.encoder_sign[1] = CAL_ENCODER_SIGN_RIGHT;
    }
    if (schema < 11) {
        if (!isfinite(candidate.speed_limit_mps) || candidate.speed_limit_mps <= 0 ||
            candidate.speed_limit_mps > APP_MAX_SPEED_MPS)
            return false;
        candidate.speed_limit_mps = APP_MAX_SPEED_MPS;
    }
    if (!param_storable(&candidate))
        return false;
    *p = candidate;
    *seq = get32(in + 8);
    return true;
}
