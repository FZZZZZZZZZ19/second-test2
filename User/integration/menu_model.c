/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "menu_model.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct { const char *name; size_t offset; float min, max, ui_scale; } Field;
/* Field order is the page order: each page edits a consecutive run of fields. */
enum {
    F_AIM_BASE, F_AIM_GAIN, F_AIM_MAX, F_SPEED_MAX, F_SPEED_MIN, F_LAT_ACCEL, F_ACCEL, F_DECEL, F_BRAKE,
    F_STEER_KD, F_RECENTER, F_TURN_BOOST, F_INNER_REVERSE, F_OUTER_MAX, F_BRAKE_LEAD, F_CORNER_MIN,
    F_SPEED_KP, F_SPEED_KI, F_FF_LEFT, F_FF_RIGHT, F_DUTY_LIMIT, F_DEBUG_SPEED, F_TUNE_TIME, F_YAW_KP, F_YAW_KI, F_YAW_KD,
    F_TRACK, F_EFF_TRACK, F_DIA_LEFT, F_DIA_RIGHT, F_COUNTS_LEFT, F_COUNTS_RIGHT,
    F_GROUND0, F_GROUND7 = F_GROUND0 + 7, F_VISION_CENTER, F_ROUND_HOLD, F_Y_FLIP_GAP,
    F_SMOOTH_WIN, F_OPHEIM_TOL, F_OPHEIM_MAX, F_COUNT
};
#define F(name, member, lo, hi) {name, offsetof(AppParam, member), lo, hi, 1}
#define H(name, member, lo, hi) {name, offsetof(AppParam, member), lo, hi, 1000}
static const Field fields[F_COUNT] = {
    [F_AIM_BASE] = F("aim base m", aim_base_m, .1f, 1.5f),
    [F_AIM_GAIN] = F("aim gain s", aim_gain_s, 0, 1),
    [F_AIM_MAX] = F("aim max m", aim_max_m, .1f, 2),
    [F_SPEED_MAX] = F("max speed m/s", speed_max_mps, .05f, APP_MAX_SPEED_MPS),
    [F_SPEED_MIN] = F("min speed m/s", speed_min_mps, .05f, APP_MAX_SPEED_MPS),
    [F_LAT_ACCEL] = F("lat accel m/s2", lat_accel_mps2, .2f, 20),
    [F_ACCEL] = F("accel m/s2", accel_mps2, .01f, 20),
    [F_DECEL] = F("decel m/s2", decel_mps2, .01f, 20),
    [F_BRAKE] = F("brake duty", brake_duty, 0, .8f),
    [F_STEER_KD] = F("steer Kd s", steer_kd_s, 0, .5f),
    [F_RECENTER] = F("recenter 0..1", recenter_gain, 0, 1),
    [F_TURN_BOOST] = F("turn boost 0..1", turn_boost, 0, 1),
    [F_INNER_REVERSE] = F("inner reverse 0..1", inner_reverse, 0, 1),
    [F_OUTER_MAX] = F("outer max x", outer_max, APP_OUTER_MAX_MIN, APP_OUTER_MAX_MAX),
    [F_BRAKE_LEAD] = F("brake lead s", brake_lead_s, 0, APP_BRAKE_LEAD_MAX),
    [F_CORNER_MIN] = F("corner min m/s", corner_min_mps, 0, APP_MAX_SPEED_MPS),
    [F_SPEED_KP] = F("speed Kp", speed_kp, 0, 10000),
    [F_SPEED_KI] = F("speed Ki", speed_ki, 0, 10000),
    [F_FF_LEFT] = F("left FF", ff_left, 0, 10000),
    [F_FF_RIGHT] = F("right FF", ff_right, 0, 10000),
    [F_DUTY_LIMIT] = F("duty limit 0..0.8", duty_limit, .001f, .8f),
    [F_DEBUG_SPEED] = F("VOFA target m/s", debug_speed_mps, 0, APP_MAX_SPEED_MPS),
    [F_TUNE_TIME] = F("tune time s", tune_duration_s, APP_TUNE_MIN_S, APP_TUNE_MAX_S),
    [F_YAW_KP] = F("yaw Kp", yaw_kp, 0, APP_YAW_GAIN_MAX),
    [F_YAW_KI] = F("yaw Ki", yaw_ki, 0, APP_YAW_GAIN_MAX),
    [F_YAW_KD] = F("yaw Kd", yaw_kd, 0, APP_YAW_KD_MAX),
    [F_TRACK] = H("wheel track mm", track_m, 30, 600),
    [F_EFF_TRACK] = H("eff track mm", effective_track_m, 0, 1500),
    [F_DIA_LEFT] = H("L wheel dia mm", wheel_left_m, 10, 300),
    [F_DIA_RIGHT] = H("R wheel dia mm", wheel_right_m, 10, 300),
    [F_COUNTS_LEFT] = F("L counts/rev", counts_left, 1, 1000000),
    [F_COUNTS_RIGHT] = F("R counts/rev", counts_right, 1, 1000000),
    [F_GROUND0 + 0] = F("ground_h0", ground_h0, -1000000, 1000000),
    [F_GROUND0 + 1] = F("ground_h1", ground_h1, -1000000, 1000000),
    [F_GROUND0 + 2] = F("ground_h2", ground_h2, -1000000, 1000000),
    [F_GROUND0 + 3] = F("ground_h3", ground_h3, -1000000, 1000000),
    [F_GROUND0 + 4] = F("ground_h4", ground_h4, -1000000, 1000000),
    [F_GROUND0 + 5] = F("ground_h5", ground_h5, -1000000, 1000000),
    [F_GROUND0 + 6] = F("ground_h6", ground_h6, -1000000, 1000000),
    [F_GROUND0 + 7] = F("ground_h7", ground_h7, -1000000, 1000000),
    [F_VISION_CENTER] = F("MCenter px", vision_center_px, 0, APP_WIDTH - 1),
    [F_ROUND_HOLD] = F("round hold ms", roundabout_hold_ms, 0, 5000),
    [F_Y_FLIP_GAP] = F("Y flip gap s", y_flip_gap_s, 0, 600),
    [F_SMOOTH_WIN] = F("smooth win", final_smooth_win, 0, 21),
    [F_OPHEIM_TOL] = F("Opheim tol px", opheim_tol, 0, 50),
    [F_OPHEIM_MAX] = F("Opheim max px", opheim_max_len, 0, 200),
};
#undef H
static const char *const control_items[] = {"run 30","image","vofa","VOFA target m/s",
    "stop","run 5","track tune","speed LPF","gyro loop","gyro view","gyro sign","back"};
static const char *const digits[] = {"1","2","3","DEL","4","5","6","CLR","7","8","9","-",".","0","SAVE","BACK"};
/* First field and field count of the pages that edit a run of fields; the last item is "back". */
static bool field_page(MenuPage page, unsigned *first, unsigned *count) {
    switch (page) {
    case MENU_DRIVE: *first = F_AIM_BASE; *count = F_SPEED_KP - F_AIM_BASE; return true;
    case MENU_PARAMS: *first = F_SPEED_KP; *count = F_TRACK - F_SPEED_KP; return true;
    case MENU_HARDWARE: *first = F_TRACK; *count = F_GROUND0 - F_TRACK; return true;
    case MENU_CAMERA_CAL: *first = F_GROUND0; *count = F_COUNT - F_GROUND0; return true;
    default: return false;
    }
}
void menu_init(MenuModel *m) { memset(m, 0, sizeof(*m)); m->candidate = m->stable = 7; }
unsigned menu_count(const MenuModel *m) {
    unsigned first, count;
    if (field_page(m->page, &first, &count)) return count + 1;
    switch (m->page) {
    case MENU_MAIN: return 3;
    case MENU_PARA: return 6;
    case MENU_CONTROL: return sizeof control_items / sizeof control_items[0];
    case MENU_KEYPAD: return 16;
    case MENU_LIVE: return 2;
    default: return 1;
    }
}
const char *menu_title(const MenuModel *m) {
    static const char *const titles[] = {"V" APP_VERSION " MAIN","para","drive","control parameters",
        "control","number input","image","motor test","hardware","camera calib","track tune","gyro view"};
    return m->page == MENU_KEYPAD ? fields[m->field].name : titles[m->page];
}
const char *menu_label(const MenuModel *m, unsigned i) {
    static const char *const main_items[] = {"start","para","control"};
    static const char *const para_items[] = {"drive","control","hardware","camera calib","save to flash","back"};
    if (i >= menu_count(m)) return "";
    unsigned first, count;
    if (field_page(m->page, &first, &count)) return i == count ? "back" : fields[first + i].name;
    switch (m->page) {
    case MENU_MAIN: return main_items[i];
    case MENU_PARA: return para_items[i];
    case MENU_CONTROL: return control_items[i];
    case MENU_KEYPAD: return digits[i];
    case MENU_LIVE: return i ? "back" : "stop";
    default: return "back";
    }
}
static void enter(MenuModel *m, MenuPage p) {
    m->cursor[m->page]=(uint8_t)m->selected;
    m->page=p; m->selected=0;
}
static void return_to(MenuModel *m, MenuPage p) {
    m->cursor[m->page]=(uint8_t)m->selected;
    m->page=p; m->selected=m->cursor[p];
    if(m->selected>=menu_count(m)) m->selected=0;
}
static MenuAction enter_track_tune(MenuModel *m) {
    m->parent = m->page;
    enter(m, MENU_TUNE_IMAGE);
    return MENU_TRACK_TUNE;
}
static void edit(MenuModel *m, unsigned field) {
    m->parent = m->page; m->field = field; m->input[0] = 0; m->input_error = false;
    enter(m, MENU_KEYPAD);
}
MenuAction menu_back(MenuModel *m) {
    switch(m->page) {
    case MENU_MAIN: return MENU_NONE;
    case MENU_KEYPAD: return_to(m,m->parent); return MENU_NONE;
    case MENU_DRIVE: case MENU_PARAMS: case MENU_HARDWARE: case MENU_CAMERA_CAL:
        return_to(m,MENU_PARA); return MENU_NONE;
    case MENU_PARA: return_to(m,MENU_MAIN); return MENU_NONE;
    case MENU_CONTROL: return_to(m,MENU_MAIN); return MENU_STOP;
    case MENU_TUNE_IMAGE: return_to(m,m->parent); return MENU_STOP;
    case MENU_IMAGE: case MENU_LIVE: return_to(m,MENU_CONTROL); return MENU_STOP;
    case MENU_GYRO_VIEW: return_to(m,MENU_CONTROL); return MENU_NONE;
    case MENU_PAGE_COUNT: return MENU_NONE;
    }
    return MENU_NONE;
}
MenuAction menu_confirm(MenuModel *m) {
    unsigned i = m->selected, first, count;
    if (field_page(m->page, &first, &count)) {
        if (i == count) return menu_back(m);
        edit(m, first + i);
        return MENU_NONE;
    }
    switch (m->page) {
    case MENU_MAIN:
        if (i == 0) return enter_track_tune(m);
        enter(m, i == 1 ? MENU_PARA : MENU_CONTROL); break;
    case MENU_PARA: {
        static const MenuPage targets[] = {MENU_DRIVE, MENU_PARAMS, MENU_HARDWARE, MENU_CAMERA_CAL};
        if (i < 4) enter(m, targets[i]);
        else if (i == 4) return MENU_SAVE;
        else return menu_back(m);
        break;
    }
    case MENU_CONTROL:
        if (i == 0 || i == 2) { enter(m, MENU_LIVE); return i ? MENU_VOFA : MENU_RUN30; }
        if (i == 5) { enter(m, MENU_LIVE); return MENU_RUN5; }
        if (i == 6) return enter_track_tune(m);
        if (i == 1) { enter(m, MENU_IMAGE); return MENU_CAMERA; }
        if (i == 7) return MENU_SPEED_LPF;
        if (i == 8) return MENU_GYRO_TOGGLE;
        if (i == 9) { enter(m, MENU_GYRO_VIEW); break; }
        if (i == 10) return MENU_GYRO_SIGN;
        if (i == 3) edit(m, F_DEBUG_SPEED);
        else { if (i == menu_count(m)-1) return menu_back(m); return MENU_STOP; }
        break;
    case MENU_GYRO_VIEW: return MENU_GYRO_ZERO;
    case MENU_KEYPAD: {
        size_t n = strlen(m->input);
        m->input_error = false;
        const char *key = menu_label(m,i);
        if ((key[0] >= '0' && key[0] <= '9') || key[0] == '.') {
            if (n < sizeof(m->input) - 1 && (key[0] != '.' || !strchr(m->input, '.'))) {
                m->input[n] = key[0]; m->input[n+1] = 0;
            } else m->input_error = true;
        } else if (i == 3) { if (n) m->input[n-1] = 0; }
        else if (i == 7) m->input[0] = 0;
        else if (i == 11) {
            if(m->input[0]=='-') memmove(m->input,m->input+1,n);
            else if(n<sizeof(m->input)-1) { memmove(m->input+1,m->input,n+1); m->input[0]='-'; }
            else m->input_error=MENU_INPUT_INVALID;
        }
        else if (i == 14) return MENU_APPLY_SAVE;
        else if (i == 15) return menu_back(m);
        break;
    }
    case MENU_IMAGE: case MENU_TUNE_IMAGE: case MENU_LIVE: return menu_back(m);
    default: break;
    }
    return MENU_NONE;
}
MenuAction menu_key(MenuModel *m, uint8_t code, uint32_t now) {
    bool keypad = m->page == MENU_KEYPAD;
    /* Installed orientation: up=5 down=4 left=2 right=6 center=1 KEY1/back=3, KEY2/back=0.
     * KEY2 has no second job on these pages, so it is a second back key (it used to fall through as 7). */
    if (code == 0) code = 3;
    if (!(code==1 || code==3 || code==4 || code==5 || (keypad && (code==2 || code==6)))) code=7;
    if (code != m->candidate) { m->candidate = code; m->candidate_ms = now; }
    if (now - m->candidate_ms < 40 || m->stable == code) return MENU_NONE;
    m->stable=code;
    if(code==7) return MENU_NONE;
    if(code==3) return menu_back(m);
    if(code==1) return menu_confirm(m);
    if(keypad) {
        int x=(int)(m->selected%4), y=(int)(m->selected/4);
        x+=code==6?1:code==2?-1:0;
        y+=code==4?1:code==5?-1:0;
        if(x>=0 && x<4 && y>=0 && y<4) m->selected=(unsigned)(y*4+x);
    } else if(code==4) m->selected=(m->selected+1)%menu_count(m);
    else if(code==5) m->selected=(m->selected+menu_count(m)-1)%menu_count(m);
    return MENU_NONE;
}

float menu_param_value(const MenuModel *m, const AppParam *p) {
    float value; memcpy(&value, (const char *)p + fields[m->field].offset, sizeof value); return value*fields[m->field].ui_scale;
}
bool menu_apply_value(const MenuModel *m, AppParam *p) {
    char *end;
    if (!m->input[0]) return false;
    float value = strtof(m->input, &end);
    const Field *f = &fields[m->field];
    if (*end || !isfinite(value) || value < f->min || value > f->max) return false;
    value/=f->ui_scale; /* hardware UI uses millimetres; AppParam remains SI */
    if (m->field == F_EFF_TRACK && value>0 && value<.03f) return false;
    if ((m->field == F_COUNTS_LEFT || m->field == F_COUNTS_RIGHT) && floorf(value)!=value) return false;
    memcpy((char *)p + f->offset, &value, sizeof value);
    return true;
}
void menu_float_text(char *out, unsigned size, float value) {
    /* Integer formatting works with the existing nano printf (no float linker flag). */
    if (!isfinite(value) || fabsf(value) > 1000000) { snprintf(out, size, "invalid"); return; }
    long milli = (long)(fabsf(value) * 1000 + .5f);
    snprintf(out, size, "%s%ld.%03ld", value < 0 ? "-" : "", milli / 1000, milli % 1000);
}
void menu_value_text(const MenuModel *m,const AppParam *p,char *out,unsigned size) {
    float value=menu_param_value(m,p);
    if(m->field<F_GROUND0 || m->field>F_GROUND7) { menu_float_text(out,size,value); return; }
    if(!isfinite(value)) { snprintf(out,size,"invalid"); return; }
    if(value==0) { snprintf(out,size,"0"); return; }
    float v=fabsf(value); int exponent=0;
    while(v>=10) { v/=10; exponent++; }
    while(v<1) { v*=10; exponent--; }
    long digits=(long)(v*10000+.5f);
    if(digits>=100000) { digits/=10; exponent++; }
    snprintf(out,size,"%s%ld.%04lde%+03d",value<0?"-":"",digits/10000,digits%10000,exponent);
}
void vofa_pack(const ControlSnapshot *s, uint8_t out[20]) {
    _Static_assert(sizeof(float) == 4, "float32 required");
    float values[4] = {s->targets.left_mps, s->feedback.speed_mps[0],
                       s->targets.right_mps, s->feedback.speed_mps[1]};
    if(!s->feedback.valid) values[1]=values[3]=NAN;
    for (unsigned i = 0; i < 4; i++) {
        uint32_t bits; memcpy(&bits, &values[i], 4);
        for (unsigned j = 0; j < 4; j++) out[4*i+j] = (uint8_t)(bits >> (8*j));
    }
    out[16] = 0; out[17] = 0; out[18] = 0x80; out[19] = 0x7f;
}
