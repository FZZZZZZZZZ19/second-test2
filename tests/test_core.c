#include "core_math.h"
#include "vehicle_param.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void put32(uint8_t *p, uint32_t x) {
    for (unsigned i = 0; i < 4; i++)
        p[i] = (uint8_t)(x >> (8 * i));
}
static void putf(uint8_t *p, float v) {
    uint32_t bits;
    memcpy(&bits, &v, 4);
    put32(p, bits);
}

/* A schema 17 record as the V1.8 firmware wrote it (54 floats from offset 32). */
enum { L_WHEEL_L, L_WHEEL_R, L_TRACK, L_EFF_TRACK, L_AXLE, L_COUNTS_L, L_COUNTS_R, L_TAU, L_KP_L, L_KI_L,
       L_KP_R, L_KI_R, L_FF_L, L_FF_R, L_ILIM, L_DUTY, L_SPEED_LIMIT, L_ACCEL, L_DECEL, L_INNER,
       L_LAT_KP, L_LAT_KD, L_LAT_TAU, L_CENTER, L_SPEED_NORMAL, L_SPEED_CORNER, L_SPEED_ELEMENT,
       L_SOFT, L_HARD, L_ELEM_TIMEOUT, L_CLEAR, L_ISLAND_D, L_ISLAND_T, L_CAM_FWD, L_ROW_NEAR, L_ROW_FAR,
       L_W_NEAR, L_W_FAR, L_JUMP, L_CONFIRM, L_RELEASE, L_H0, L_H7 = L_H0 + 7, L_DEBUG_SPEED,
       L_BODY_L, L_BODY_W, L_TUNE_SPEED, L_TUNE_DURATION, L_COUNT };

static void make_legacy(uint8_t rec[APP_PARAM_RECORD_BYTES]) {
    float f[L_COUNT] = {0};
    f[L_WHEEL_L] = f[L_WHEEL_R] = .0337f;
    f[L_TRACK] = .1666f;
    f[L_COUNTS_L] = f[L_COUNTS_R] = 2048;
    f[L_TAU] = .025f;
    f[L_KP_L] = .5f; f[L_KP_R] = .7f;
    f[L_KI_L] = .3f; f[L_KI_R] = .5f;
    f[L_FF_L] = .1f; f[L_FF_R] = .12f;
    f[L_ILIM] = .2f;
    f[L_DUTY] = .3f;
    f[L_ACCEL] = 4;
    f[L_H0] = .0045f; f[L_H0 + 4] = -.003f; f[L_H0 + 5] = .56f; f[L_H7] = .0137f;
    f[L_DEBUG_SPEED] = .5f;
    f[L_TUNE_SPEED] = 1.2f;
    f[L_TUNE_DURATION] = 8;
    memset(rec, 0xff, APP_PARAM_RECORD_BYTES);
    put32(rec, 0x53545631u);
    put32(rec + 4, 17);
    put32(rec + 8, 5);
    put32(rec + 12, 55u | (20u << 8) | (50u << 16)); /* float count + yaw Kp .20, Ki .50 */
    put32(rec + 20, APP_FLAG_GYRO_LOOP);
    put32(rec + 24, 1u << 8); /* left encoder sign negative */
    put32(rec + 28, 0);
    for (unsigned i = 0; i < L_COUNT; i++)
        putf(rec + 32 + 4 * i, f[i]);
    put32(rec + 248, app_crc32(rec, 248));
    put32(rec + 252, 0x434F4D54u);
}

int main(void) {
    for (unsigned prev = 0; prev < 65536; prev++) {
        assert(app_count_delta((uint16_t)(prev + 123), (uint16_t)prev) == 123);
        assert(app_count_delta((uint16_t)(prev - 123), (uint16_t)prev) == -123);
    }
    assert(app_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    assert(app_clamp(5, 0, 1) == 1 && app_clamp(-5, 0, 1) == 0 && app_clamp(.3f, 0, 1) == .3f);

    AppParam p;
    param_defaults(&p);
    assert(param_valid(&p) && param_storable(&p));
    assert(fabsf(param_track(&p) - .1666f) < 1e-6f);
    p.effective_track_m = .2f;
    assert(fabsf(param_track(&p) - .2f) < 1e-6f);
    p.effective_track_m = 0;

    /* Round trip. */
    uint8_t rec[APP_PARAM_RECORD_BYTES];
    AppParam q;
    uint32_t seq;
    p.aim_base_m = .42f;
    p.brake_duty = .3f;
    p.flags = APP_FLAG_GYRO_LOOP | APP_FLAG_GYRO_INVERT;
    p.encoder_sign[0] = -1; p.encoder_sign[1] = 1;
    assert(param_encode(&p, 9, rec));
    assert(param_decode(rec, &q, &seq) && seq == 9);
    assert(memcmp(&p, &q, sizeof p) == 0);
    rec[100] ^= 1; /* any flipped bit breaks the CRC */
    assert(!param_decode(rec, &q, &seq));
    rec[100] ^= 1;
    put32(rec + 4, 99); put32(rec + 248, app_crc32(rec, 248));
    assert(!param_decode(rec, &q, &seq)); /* unknown schema */

    /* Validation. */
    param_defaults(&q);
    q.speed_min_mps = q.speed_max_mps + .1f;
    assert(!param_valid(&q));
    param_defaults(&q); q.aim_max_m = q.aim_base_m - .01f; assert(!param_valid(&q));
    param_defaults(&q); q.duty_limit = .9f; assert(!param_valid(&q));
    param_defaults(&q); q.lat_accel_mps2 = NAN; assert(!param_valid(&q));
    param_defaults(&q); q.wheel_left_m = 0; assert(!param_valid(&q) && param_storable(&q));
    param_defaults(&q); q.flags = 1u; assert(!param_valid(&q)); /* unknown flag bit */
    param_defaults(&q); q.steer_kd_s = -.01f; assert(!param_valid(&q));
    param_defaults(&q); q.steer_kd_s = .6f; assert(!param_valid(&q));
    param_defaults(&q); q.recenter_gain = 1.1f; assert(!param_valid(&q));
    param_defaults(&q); q.recenter_gain = -.1f; assert(!param_valid(&q));
    param_defaults(&q); q.vision_center_px = APP_WIDTH; assert(!param_valid(&q));
    param_defaults(&q); q.roundabout_hold_ms = -1; assert(!param_valid(&q));
    param_defaults(&q); assert(q.img_period_s == 4);
    param_defaults(&q); q.img_period_s = .5f; assert(!param_valid(&q));
    param_defaults(&q); q.img_period_s = 61; assert(!param_valid(&q));
    param_defaults(&q); q.flags = APP_FLAG_IMG_TX; assert(param_valid(&q));
    param_defaults(&q); q.flags = APP_FLAG_S2_ONLY; assert(param_valid(&q));
    param_defaults(&q); assert(q.turn_boost == APP_TURN_BOOST_DEFAULT);
    param_defaults(&q); q.turn_boost = 0; assert(param_valid(&q));
    param_defaults(&q); q.turn_boost = 1; assert(param_valid(&q));
    param_defaults(&q); q.turn_boost = 1.1f; assert(!param_valid(&q));
    param_defaults(&q); q.turn_boost = -.1f; assert(!param_valid(&q));
    param_defaults(&q); assert(q.yaw_kd == APP_YAW_KD_DEFAULT);
    param_defaults(&q); q.yaw_kd = APP_YAW_KD_MAX; assert(param_valid(&q));
    param_defaults(&q); q.yaw_kd = APP_YAW_KD_MAX + .1f; assert(!param_valid(&q));
    param_defaults(&q); q.yaw_kd = -.1f; assert(!param_valid(&q));

    /* Schema 22 appends vision_center_px and roundabout_hold_ms; a schema 21 record (36 floats)
     * still loads and takes the defaults for them, keeping everything it carried. */
    param_defaults(&p);
    p.aim_base_m = .42f; p.steer_kd_s = .07f; p.recenter_gain = .6f;
    p.vision_center_px = 88; p.roundabout_hold_ms = 750;
    assert(param_encode(&p, 11, rec) && param_decode(rec, &q, &seq));
    assert(q.vision_center_px == 88 && q.roundabout_hold_ms == 750);
    uint8_t old21[APP_PARAM_RECORD_BYTES];
    memcpy(old21, rec, sizeof old21);
    put32(old21 + 4, 21); put32(old21 + 12, 36);
    memset(old21 + 32 + 36 * 4, 0xff, 8); /* the two floats did not exist in schema 21 */
    put32(old21 + 248, app_crc32(old21, 248));
    assert(param_decode(old21, &q, &seq) && seq == 11);
    assert(q.aim_base_m == .42f);
    param_defaults(&p);
    assert(q.vision_center_px == p.vision_center_px && q.roundabout_hold_ms == p.roundabout_hold_ms);
    put32(old21 + 12, 38); put32(old21 + 248, app_crc32(old21, 248));
    assert(!param_decode(old21, &q, &seq)); /* schema 21 with the schema 22 float count */
    param_defaults(&p);

    /* Schema 24 appends remote_duty; a schema 23 record (39 floats) still loads with the default. */
    p.img_period_s = 7; p.flags |= APP_FLAG_IMG_TX; p.vision_center_px = 91;
    assert(param_encode(&p, 12, rec) && param_decode(rec, &q, &seq) && seq == 12);
    assert(q.img_period_s == 7 && (q.flags & APP_FLAG_IMG_TX) && memcmp(&p, &q, sizeof p) == 0);
    uint8_t old22[APP_PARAM_RECORD_BYTES];
    memcpy(old22, rec, sizeof old22);
    put32(old22 + 4, 22); put32(old22 + 12, 38);
    put32(old22 + 16, APP_FLAG_GYRO_LOOP);
    memset(old22 + 32 + 38 * 4, 0xff, 4); /* the float did not exist in schema 22 */
    put32(old22 + 248, app_crc32(old22, 248));
    assert(param_decode(old22, &q, &seq) && seq == 12 && q.vision_center_px == 91);
    assert(q.img_period_s == APP_IMG_PERIOD_DEFAULT_S && q.flags == APP_FLAG_GYRO_LOOP);
    put32(old22 + 12, 39); put32(old22 + 248, app_crc32(old22, 248));
    assert(!param_decode(old22, &q, &seq)); /* schema 22 with the schema 23 float count */
    param_defaults(&p);

    /* Schema 25 appends turn_boost; a schema 24 record (40 floats) still loads with the default and keeps
     * everything it carried, remote_duty included. */
    param_defaults(&p);
    p.turn_boost = .25f; p.remote_duty = .4f; p.aim_base_m = .37f;
    assert(param_encode(&p, 13, rec) && param_decode(rec, &q, &seq) && seq == 13);
    p.flags |= APP_FLAG_S2_ONLY;
    assert(param_encode(&p, 13, rec) && param_decode(rec, &q, &seq) && seq == 13);
    assert(q.turn_boost == .25f && (q.flags & APP_FLAG_S2_ONLY) && memcmp(&p, &q, sizeof p) == 0);
    uint8_t old24[APP_PARAM_RECORD_BYTES];
    memcpy(old24, rec, sizeof old24);
    put32(old24 + 4, 24); put32(old24 + 12, 40);
    memset(old24 + 32 + 40 * 4, 0xff, 4);                           /* the float did not exist in schema 24 */
    put32(old24 + 248, app_crc32(old24, 248));
    assert(param_decode(old24, &q, &seq) && seq == 13);
    assert(q.remote_duty == .4f && q.aim_base_m == .37f);
    assert(q.turn_boost == APP_TURN_BOOST_DEFAULT);                 /* default, not the 0.25 that was written */
    put32(old24 + 12, 41); put32(old24 + 248, app_crc32(old24, 248));
    assert(!param_decode(old24, &q, &seq));                         /* schema 24 with the schema 25 float count */
    param_defaults(&p);

    /* Schema 26 appends yaw_kd; a schema 25 record (41 floats) still loads with the default. */
    param_defaults(&p);
    p.yaw_kd = .4f; p.turn_boost = .35f;
    assert(param_encode(&p, 14, rec) && param_decode(rec, &q, &seq) && seq == 14);
    assert(q.yaw_kd == .4f && memcmp(&p, &q, sizeof p) == 0);
    uint8_t old25[APP_PARAM_RECORD_BYTES];
    memcpy(old25, rec, sizeof old25);
    put32(old25 + 4, 25); put32(old25 + 12, 41);
    memset(old25 + 32 + 41 * 4, 0xff, 4);
    put32(old25 + 248, app_crc32(old25, 248));
    assert(param_decode(old25, &q, &seq) && q.turn_boost == .35f);
    assert(q.yaw_kd == APP_YAW_KD_DEFAULT);
    put32(old25 + 12, 42); put32(old25 + 248, app_crc32(old25, 248));
    assert(!param_decode(old25, &q, &seq));
    param_defaults(&p);

    /* The V1.8 record still loads: geometry, calibration and wheel-speed tuning survive. */
    make_legacy(rec);
    assert(param_decode(rec, &q, &seq) && seq == 5);
    assert(fabsf(q.wheel_left_m - .0337f) < 1e-7f && fabsf(q.track_m - .1666f) < 1e-7f);
    assert(q.counts_left == 2048 && q.counts_right == 2048);
    assert(fabsf(q.speed_kp - .6f) < 1e-6f && fabsf(q.speed_ki - .4f) < 1e-6f);
    assert(fabsf(q.ff_left - .1f) < 1e-7f && fabsf(q.ff_right - .12f) < 1e-7f);
    assert(fabsf(q.duty_limit - .3f) < 1e-7f && fabsf(q.accel_mps2 - 4) < 1e-7f);
    assert(fabsf(q.speed_max_mps - 1.2f) < 1e-6f && fabsf(q.tune_duration_s - 8) < 1e-6f);
    assert(fabsf(q.yaw_kp - .2f) < 1e-6f && fabsf(q.yaw_ki - .5f) < 1e-6f);
    assert(fabsf(q.ground_h0 - .0045f) < 1e-7f && fabsf(q.ground_h7 - .0137f) < 1e-7f);
    assert(q.flags == APP_FLAG_GYRO_LOOP && q.encoder_sign[0] == -1 && q.encoder_sign[1] == 1);
    /* New fields come from the defaults. */
    param_defaults(&p);
    assert(q.aim_base_m == p.aim_base_m && q.lat_accel_mps2 == p.lat_accel_mps2);
    put32(rec + 12, 54u); put32(rec + 248, app_crc32(rec, 248));
    assert(!param_decode(rec, &q, &seq)); /* wrong float count */
    puts("PASS: counter/CRC, schema 26 round trip, schema 25-21 load, validation, schema 17 migration");
    return 0;
}
