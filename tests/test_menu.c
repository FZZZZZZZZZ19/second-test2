#include "menu_model.h"
#include "maintenance.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void pick(MenuModel *m, const char *label) {
    for (unsigned i = 0; i < menu_count(m); i++)
        if (!strcmp(menu_label(m, i), label)) { m->selected = i; return; }
    assert(!"missing menu label");
}
static uint32_t key_ms = 5000;
/* One debounced key press and release; a held key must not repeat. */
static MenuAction way(MenuModel *m, uint8_t key) {
    menu_key(m, key, ++key_ms); key_ms += 40;
    MenuAction a = menu_key(m, key, key_ms);
    key_ms += 1000; assert(menu_key(m, key, key_ms) == MENU_NONE);
    menu_key(m, 7, ++key_ms); key_ms += 40; menu_key(m, 7, key_ms);
    return a;
}
static void type(MenuModel *m, const char *keys) {
    for (; *keys; keys++) {
        char label[2] = {*keys, 0};
        pick(m, label);
        assert(menu_confirm(m) == MENU_NONE);
    }
}
/* Open the field called `name` on the current page, type `keys`, and try to apply it. */
static bool edit_field(MenuModel *m, AppParam *p, const char *name, const char *keys) {
    pick(m, name);
    assert(menu_confirm(m) == MENU_NONE && m->page == MENU_KEYPAD);
    assert(!strcmp(menu_title(m), name));
    type(m, keys);
    pick(m, "SAVE");
    assert(menu_confirm(m) == MENU_APPLY_SAVE);
    bool ok = menu_apply_value(m, p);
    pick(m, "BACK");
    assert(menu_confirm(m) == MENU_NONE);
    return ok;
}

int main(void) {
    MenuModel m;
    AppParam p;
    param_defaults(&p);
    menu_init(&m);

    /* Main page and key handling. */
    assert(m.page == MENU_MAIN && menu_count(&m) == 3);
    assert(!strcmp(menu_label(&m, 0), "start") && !strcmp(menu_label(&m, 1), "para") &&
           !strcmp(menu_label(&m, 2), "control"));
    assert(menu_key(&m, 4, 10) == MENU_NONE);
    menu_key(&m, 7, 25); menu_key(&m, 7, 70); assert(m.selected == 0); /* contact bounce is ignored */
    way(&m, 3); assert(m.page == MENU_MAIN && m.selected == 0);       /* back on the main page does nothing */
    /* KEY2 (code 0) is a second back key: same effect as KEY1 (code 3). */
    m.selected = 1;
    way(&m, 1); assert(m.page == MENU_PARA);                            /* center enters para */
    way(&m, 0); assert(m.page == MENU_MAIN);                            /* KEY2 goes back */
    m.selected = 0;
    way(&m, 5); assert(m.selected == 2);                                /* up wraps */
    way(&m, 4); assert(m.selected == 0);
    way(&m, 4); assert(m.selected == 1);
    way(&m, 6); assert(m.selected == 1);                                /* left/right only matter on the keypad */
    assert(!strcmp(menu_title(&m), "V" APP_VERSION " MAIN"));

    /* start: track tune with the main page as its parent; back stops the run. */
    m.selected = 0;
    assert(way(&m, 1) == MENU_TRACK_TUNE && m.page == MENU_TUNE_IMAGE && m.parent == MENU_MAIN);
    assert(way(&m, 3) == MENU_STOP && m.page == MENU_MAIN && m.selected == 0);

    /* para pages: counts and labels. */
    m.selected = 1; way(&m, 1);
    assert(m.page == MENU_PARA && menu_count(&m) == 6);
    assert(!strcmp(menu_label(&m, 0), "drive") && !strcmp(menu_label(&m, 3), "camera calib") &&
           !strcmp(menu_label(&m, 4), "save to flash") && !strcmp(menu_label(&m, 5), "back"));
    pick(&m, "drive"); way(&m, 1);
    assert(m.page == MENU_DRIVE && menu_count(&m) == 17 && !strcmp(menu_label(&m, 16), "back"));
    assert(!strcmp(menu_label(&m, 0), "aim base m") && !strcmp(menu_label(&m, 8), "brake duty") &&
           !strcmp(menu_label(&m, 9), "steer Kd s") && !strcmp(menu_label(&m, 10), "recenter 0..1") &&
           !strcmp(menu_label(&m, 11), "turn boost 0..1"));
    assert(edit_field(&m, &p, "steer Kd s", "0.05") && fabsf(p.steer_kd_s - .05f) < 1e-6f);
    assert(!edit_field(&m, &p, "steer Kd s", "0.9") && fabsf(p.steer_kd_s - .05f) < 1e-6f);
    assert(p.turn_boost == APP_TURN_BOOST_DEFAULT);
    assert(edit_field(&m, &p, "turn boost 0..1", "0.3") && fabsf(p.turn_boost - .3f) < 1e-6f);
    assert(edit_field(&m, &p, "inner reverse 0..1", "0.5") && fabsf(p.inner_reverse - .5f) < 1e-6f);
    assert(!edit_field(&m, &p, "inner reverse 0..1", "1.5") && fabsf(p.inner_reverse - .5f) < 1e-6f);
    p.inner_reverse = APP_INNER_REVERSE_DEFAULT;
    assert(edit_field(&m, &p, "outer max x", "0.8") && fabsf(p.outer_max - .8f) < 1e-6f);
    assert(!edit_field(&m, &p, "outer max x", "2.5") && fabsf(p.outer_max - .8f) < 1e-6f);
    p.outer_max = APP_OUTER_MAX_DEFAULT;
    assert(p.brake_lead_s == APP_BRAKE_LEAD_DEFAULT);
    assert(edit_field(&m, &p, "brake lead s", "0.1") && fabsf(p.brake_lead_s - .1f) < 1e-6f);
    assert(!edit_field(&m, &p, "brake lead s", "0.9") && fabsf(p.brake_lead_s - .1f) < 1e-6f);
    assert(edit_field(&m, &p, "brake lead s", "0"));
    assert(p.corner_min_mps == APP_CORNER_MIN_DEFAULT);
    assert(edit_field(&m, &p, "corner min m/s", "4.5") && fabsf(p.corner_min_mps - 4.5f) < 1e-6f);
    assert(!edit_field(&m, &p, "corner min m/s", "9") && fabsf(p.corner_min_mps - 4.5f) < 1e-6f);
    assert(edit_field(&m, &p, "corner min m/s", "0"));
    assert(edit_field(&m, &p, "turn boost 0..1", "0") && p.turn_boost == 0);
    assert(!edit_field(&m, &p, "turn boost 0..1", "1.5") && p.turn_boost == 0);
    assert(edit_field(&m, &p, "turn boost 0..1", "0.6"));
    assert(edit_field(&m, &p, "recenter 0..1", "0.4") && fabsf(p.recenter_gain - .4f) < 1e-6f);
    assert(!edit_field(&m, &p, "recenter 0..1", "1.5") && fabsf(p.recenter_gain - .4f) < 1e-6f);
    p.steer_kd_s = APP_STEER_KD_DEFAULT_S;
    p.recenter_gain = APP_RECENTER_DEFAULT;

    /* Edit a value: the typed text is applied only when it is in range. */
    assert(edit_field(&m, &p, "aim base m", "0.45") && fabsf(p.aim_base_m - .45f) < 1e-6f);
    assert(m.page == MENU_DRIVE && !strcmp(menu_label(&m, m.selected), "aim base m")); /* cursor kept */
    assert(!edit_field(&m, &p, "aim base m", "5") && fabsf(p.aim_base_m - .45f) < 1e-6f);
    assert(!edit_field(&m, &p, "max speed m/s", "9") && p.speed_max_mps == 1.0f);
    assert(edit_field(&m, &p, "max speed m/s", "1.5") && fabsf(p.speed_max_mps - 1.5f) < 1e-6f);
    assert(edit_field(&m, &p, "lat accel m/s2", "4") && p.lat_accel_mps2 == 4);
    assert(edit_field(&m, &p, "brake duty", "0.3") && fabsf(p.brake_duty - .3f) < 1e-6f);
    assert(param_valid(&p));
    /* Empty input is not a value. */
    pick(&m, "aim gain s"); menu_confirm(&m);
    assert(!menu_apply_value(&m, &p));
    menu_value_text(&m, &p, (char[16]){0}, 16);
    assert(fabsf(menu_param_value(&m, &p) - p.aim_gain_s) < 1e-6f);
    assert(way(&m, 3) == MENU_NONE && m.page == MENU_DRIVE);
    assert(way(&m, 3) == MENU_NONE && m.page == MENU_PARA && m.selected == 0);

    /* Keypad editing keys. */
    pick(&m, "drive"); way(&m, 1);
    pick(&m, "aim gain s"); menu_confirm(&m);
    type(&m, "12.3.");
    assert(!strcmp(m.input, "12.3") && m.input_error);                 /* a second '.' is refused */
    type(&m, "4"); assert(!strcmp(m.input, "12.34") && !m.input_error); /* the next key clears the flag */
    pick(&m, "DEL"); menu_confirm(&m); assert(!strcmp(m.input, "12.3"));
    pick(&m, "-"); menu_confirm(&m); assert(!strcmp(m.input, "-12.3"));
    pick(&m, "-"); menu_confirm(&m); assert(!strcmp(m.input, "12.3"));
    pick(&m, "CLR"); menu_confirm(&m); assert(m.input[0] == 0);
    type(&m, "123456789012345");
    assert(strlen(m.input) == 15);
    type(&m, "1"); assert(strlen(m.input) == 15 && m.input_error);
    assert(menu_apply_value(&m, &p) == false);
    way(&m, 3); way(&m, 3);                                              /* keypad -> drive -> para */

    /* Keypad navigation is a 4x4 grid; the arrow keys stay inside it. */
    pick(&m, "drive"); way(&m, 1); pick(&m, "aim base m"); menu_confirm(&m);
    assert(m.page == MENU_KEYPAD && m.selected == 0);
    way(&m, 6); assert(m.selected == 1);
    way(&m, 4); assert(m.selected == 5);
    way(&m, 2); way(&m, 2); assert(m.selected == 4);                    /* stops at the left edge */
    way(&m, 5); way(&m, 5); assert(m.selected == 0);
    assert(way(&m, 3) == MENU_NONE && m.page == MENU_DRIVE);
    way(&m, 3);

    /* control parameters (speed loop, tuning, yaw gains). */
    pick(&m, "control"); way(&m, 1);
    assert(m.page == MENU_PARAMS && !strcmp(menu_title(&m), "control parameters") && menu_count(&m) == 11);
    assert(edit_field(&m, &p, "speed Kp", "0.8") && fabsf(p.speed_kp - .8f) < 1e-6f);
    assert(edit_field(&m, &p, "duty limit 0..0.8", "0.5") && fabsf(p.duty_limit - .5f) < 1e-6f);
    assert(!edit_field(&m, &p, "duty limit 0..0.8", "0.9"));
    assert(edit_field(&m, &p, "VOFA target m/s", "0.2") && fabsf(p.debug_speed_mps - .2f) < 1e-6f);
    assert(!edit_field(&m, &p, "tune time s", "0.1") && !edit_field(&m, &p, "tune time s", "99"));
    assert(edit_field(&m, &p, "tune time s", "15") && p.tune_duration_s == 15);
    assert(!edit_field(&m, &p, "yaw Kp", "25") && edit_field(&m, &p, "yaw Kp", "8") && p.yaw_kp == 8);
    assert(p.yaw_kd == 0 && edit_field(&m, &p, "yaw Kd", "0.5") && fabsf(p.yaw_kd - .5f) < 1e-6f);
    assert(!edit_field(&m, &p, "yaw Kd", "3") && edit_field(&m, &p, "yaw Kd", "0"));
    assert(edit_field(&m, &p, "yaw Ki", "1"));
    p.yaw_kp = APP_YAW_KP_DEFAULT;
    assert(param_valid(&p));
    way(&m, 3);

    /* hardware page is in millimetres; counts are integers; effective track is 0 or at least 30 mm. */
    pick(&m, "hardware"); way(&m, 1);
    assert(m.page == MENU_HARDWARE && menu_count(&m) == 7);
    assert(edit_field(&m, &p, "wheel track mm", "170") && fabsf(p.track_m - .17f) < 1e-6f);
    pick(&m, "wheel track mm"); menu_confirm(&m);
    char text[24];
    menu_value_text(&m, &p, text, sizeof text);
    assert(!strcmp(text, "170.000"));
    way(&m, 3);
    assert(edit_field(&m, &p, "L wheel dia mm", "34") && fabsf(p.wheel_left_m - .034f) < 1e-6f);
    assert(!edit_field(&m, &p, "R wheel dia mm", "500"));
    assert(!edit_field(&m, &p, "L counts/rev", "2048.5") && edit_field(&m, &p, "L counts/rev", "4096") &&
           p.counts_left == 4096);
    assert(!edit_field(&m, &p, "eff track mm", "20") && edit_field(&m, &p, "eff track mm", "190") &&
           fabsf(param_track(&p) - .19f) < 1e-6f);
    assert(edit_field(&m, &p, "eff track mm", "0") && p.effective_track_m == 0);
    assert(way(&m, 3) == MENU_NONE && m.page == MENU_PARA);

    /* camera calibration: eight coefficients shown in scientific notation. */
    pick(&m, "camera calib"); way(&m, 1);
    assert(m.page == MENU_CAMERA_CAL && menu_count(&m) == 15 && !strcmp(menu_label(&m, 7), "ground_h7"));
    assert(!strcmp(menu_label(&m, 8), "MCenter px") && !strcmp(menu_label(&m, 9), "round hold ms") &&
           !strcmp(menu_label(&m, 10), "Y flip gap s") && !strcmp(menu_label(&m, 11), "smooth win") &&
           !strcmp(menu_label(&m, 12), "Opheim tol px") && !strcmp(menu_label(&m, 13), "Opheim max px") &&
           !strcmp(menu_label(&m, 14), "back"));
    assert(edit_field(&m, &p, "ground_h7", "-0.000001") && fabsf(p.ground_h7 + 1e-6f) < 1e-12f);
    pick(&m, "ground_h7"); menu_confirm(&m);
    menu_value_text(&m, &p, text, sizeof text);
    assert(!strcmp(text, "-1.0000e-06"));
    way(&m, 3);
    p.ground_h0 = 0;
    pick(&m, "ground_h0"); menu_confirm(&m);
    menu_value_text(&m, &p, text, sizeof text); assert(!strcmp(text, "0"));
    way(&m, 3); /* keypad -> camera calib */
    /* Vision params live on the same page: centre column and roundabout hold. */
    assert(edit_field(&m, &p, "MCenter px", "88") && p.vision_center_px == 88);
    assert(edit_field(&m, &p, "round hold ms", "750") && p.roundabout_hold_ms == 750);
    assert(edit_field(&m, &p, "Y flip gap s", "45") && p.y_flip_gap_s == 45);
    assert(edit_field(&m, &p, "smooth win", "7") && p.final_smooth_win == 7);
    assert(edit_field(&m, &p, "Opheim tol px", "3.5") && p.opheim_tol == 3.5f);
    assert(edit_field(&m, &p, "Opheim max px", "25") && p.opheim_max_len == 25);
    assert(!edit_field(&m, &p, "MCenter px", "200"));
    assert(!edit_field(&m, &p, "round hold ms", "6000"));
    assert(!edit_field(&m, &p, "Y flip gap s", "700"));
    assert(!edit_field(&m, &p, "smooth win", "30"));
    assert(!edit_field(&m, &p, "Opheim tol px", "60"));
    assert(!edit_field(&m, &p, "Opheim max px", "300"));
    way(&m, 3); /* camera calib -> para */

    /* save to flash and back. */
    pick(&m, "save to flash"); assert(menu_confirm(&m) == MENU_SAVE);
    pick(&m, "back"); assert(menu_confirm(&m) == MENU_NONE && m.page == MENU_MAIN && m.selected == 1);

    /* control page actions. */
    pick(&m, "control"); way(&m, 1);
    assert(m.page == MENU_CONTROL && menu_count(&m) == 12);
    pick(&m, "run 30"); assert(menu_confirm(&m) == MENU_RUN30 && m.page == MENU_LIVE);
    assert(menu_count(&m) == 2 && !strcmp(menu_label(&m, 0), "stop"));
    assert(way(&m, 3) == MENU_STOP && m.page == MENU_CONTROL);
    pick(&m, "run 5"); assert(menu_confirm(&m) == MENU_RUN5);
    way(&m, 3);
    pick(&m, "vofa"); assert(menu_confirm(&m) == MENU_VOFA);
    way(&m, 3);
    pick(&m, "image"); assert(menu_confirm(&m) == MENU_CAMERA && m.page == MENU_IMAGE);
    assert(way(&m, 3) == MENU_STOP && m.page == MENU_CONTROL);
    pick(&m, "track tune"); assert(menu_confirm(&m) == MENU_TRACK_TUNE && m.parent == MENU_CONTROL);
    way(&m, 3);
    pick(&m, "speed LPF"); assert(menu_confirm(&m) == MENU_SPEED_LPF);
    pick(&m, "gyro loop"); assert(menu_confirm(&m) == MENU_GYRO_TOGGLE);
    pick(&m, "gyro sign"); assert(menu_confirm(&m) == MENU_GYRO_SIGN);
    pick(&m, "gyro view"); assert(menu_confirm(&m) == MENU_NONE && m.page == MENU_GYRO_VIEW);
    assert(menu_confirm(&m) == MENU_GYRO_ZERO);
    assert(way(&m, 3) == MENU_NONE && m.page == MENU_CONTROL);
    pick(&m, "VOFA target m/s"); assert(menu_confirm(&m) == MENU_NONE && m.page == MENU_KEYPAD);
    way(&m, 3);
    pick(&m, "back"); assert(menu_confirm(&m) == MENU_STOP && m.page == MENU_MAIN);

    /* Number formatting avoids %f (nano printf). */
    char t[16];
    menu_float_text(t, sizeof t, 1.2345f); assert(!strcmp(t, "1.235") || !strcmp(t, "1.234"));
    menu_float_text(t, sizeof t, -.5f); assert(!strcmp(t, "-0.500"));
    menu_float_text(t, sizeof t, NAN); assert(!strcmp(t, "invalid"));
    menu_float_text(t, sizeof t, 2e6f); assert(!strcmp(t, "invalid"));

    /* VOFA packet: four float32 (target L, L, target R, R) and the JustFloat tail. */
    ControlSnapshot s;
    memset(&s, 0, sizeof s);
    s.targets.left_mps = .5f; s.targets.right_mps = .75f;
    s.feedback.valid = true;
    s.feedback.speed_mps[0] = .4f; s.feedback.speed_mps[1] = .7f;
    uint8_t out[20];
    vofa_pack(&s, out);
    float f[4];
    memcpy(f, out, 16);
    assert(f[0] == .5f && f[1] == .4f && f[2] == .75f && f[3] == .7f);
    assert(out[16] == 0 && out[17] == 0 && out[18] == 0x80 && out[19] == 0x7f);
    s.feedback.valid = false;
    vofa_pack(&s, out); memcpy(f, out, 16);
    assert(isnan(f[1]) && isnan(f[3]) && f[0] == .5f);
    puts("PASS: menu pages, keypad editing, range checks, mm/scientific display, actions, VOFA packet");
    return 0;
}
