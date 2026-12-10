/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "app_runtime.h"
#include "menu_model.h"
#include "menu_font.h"
#include "menu_display.h"
#include "maintenance.h"
#include "image_tx.h"
#include "zf_common_headfile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
enum { TUNE_PREVIEW_PERIOD_MS = 100 };
static MenuModel menu;
static MenuPage drawn_page;
static uint32_t last_screen, last_image, last_vofa;
static bool vofa_enabled, tune_active, vofa_streaming;
static ImageTx img_tx; /* Bluetooth picture in flight; 2.8 KB */
static uint8_t vofa_buf[20];   /* one VOFA packet queued for the non-blocking sender */
static uint8_t vofa_len, vofa_pos;
/* 事件文本（视觉状态机变化）用 4 槽队列：发不完也不丢，并且优先于 VOFA 和下一张图片。 */
#define MSG_SLOTS 4
#define MSG_BYTES 20
static char msg_q[MSG_SLOTS][MSG_BYTES];
static uint8_t msg_head, msg_count, msg_pos;

void debug_view_uart_message(const char *text) {
    if (!text)
        return;
    if (msg_count == MSG_SLOTS) {          /* 满了丢最旧的一条 */
        msg_head = (uint8_t)((msg_head + 1) % MSG_SLOTS);
        msg_count--;
    }
    snprintf(msg_q[(msg_head + msg_count) % MSG_SLOTS], MSG_BYTES, "%.16s\r\n", text);
    msg_count++;
}
static VisionElementDebug tune_element;
static uint32_t tune_request_session;
static char message[27] = "U/D OK; K1 back";
static char row_cache[10][21];
static uint8_t row_style[10];
static bool row_valid[10];
static unsigned grid_selected = 16;
static void clear_screen(void) { menu_display_clear(); memset(row_valid, 0, sizeof row_valid); grid_selected = 16; }
static void styled_line(unsigned row, const char *text, unsigned scale, bool selected) {
    if (row >= 10 || row*16 + scale*16 > MENU_DISPLAY_HEIGHT) return;
    char clipped[21];
    snprintf(clipped, sizeof clipped, "%.*s", (int)(16/scale), text);
    uint8_t style = (uint8_t)(scale | (selected ? 4 : 0));
    if (row_valid[row] && row_style[row] == style && !strcmp(row_cache[row], clipped)) return;
    menu_font_text(row*16, clipped, scale, selected);
    strcpy(row_cache[row], clipped); row_style[row] = style; row_valid[row] = true;
}
static void line(unsigned row, const char *text) { styled_line(row,text,1,false); }
static void draw_tune_element(const ControlSnapshot *s) {
    char text[32];
    /* Bottom line: the state and flag the vision returned for this frame; L: running on the held arc. */
    if (tune_element.available)
        snprintf(text, sizeof text, "state %u flag %u%s", (unsigned)tune_element.state,
                 (unsigned)tune_element.flag, s->lost ? " L" : "");
    else
        snprintf(text, sizeof text, "state - %s", s->lost ? "LOST" : "ok");
    styled_line(9,text,1,true);
}
static void note(const char *text) { snprintf(message, sizeof message, "%.26s", text); }
void debug_view_note(const char *text) { note(text); }
static void stop_all(const ControlSnapshot *s) {
    vofa_enabled = false; tune_active = false;
    app_exchange_request(s->mode == RUN_FAULT ? REQ_RESET : REQ_HALT);
    (void)camera_frame_set_running(false);
    note("motor+camera stopped");
}
bool debug_view_binary_stream(void) {
    return vofa_streaming;
}

void debug_view_init(void) {
    menu_init(&menu);
    image_tx_init(&img_tx);
    drawn_page = (MenuPage)255;
    menu_display_init();
    clear_screen();
    /* UART3 is kept exclusively binary once VOFA is enabled. */
}
static bool save_parameters(const AppParam *candidate,const ControlSnapshot *s) {
    MaintenanceCheck check=maintenance_save_check(s,candidate);
    if(check!=MAINT_OK) {
        note(check==MAINT_MODE?"SAVE: STOP FIRST":check==MAINT_OUTPUT?"SAVE: PWM NOT ZERO":
             check==MAINT_MOTION?"SAVE: WHEELS MOVE":"SAVE: BAD PARAM");
        return false;
    }
    (void)camera_frame_set_running(false);
    motor_brake_zero(); pit_disable(TIM6_PIT);
    bool ok=param_store_save(candidate);
    if(ok) {
        BoardIrqToken token=board_irq_save(); g_app_param=*candidate; board_irq_restore(token);
    }
    board_clock_init(); (void)side_encoder_init(); app_control_init();
    pit_ms_init(TIM6_PIT,APP_CONTROL_PERIOD_MS);
    /* Keep the current pressed key stable across clock reset: no second save until release. */
    menu.candidate_ms=0; last_screen=0; last_vofa=0;
    note(ok?"saved to flash":"FLASH SAVE FAILED");
    return ok;
}
static void action(MenuAction a, const ControlSnapshot *s) {
    switch (a) {
    case MENU_TRACK_TUNE:
        tune_element = (VisionElementDebug){0};
        if (s->mode != RUN_STATIC_DEBUG) { note("stop first"); break; }
        if ((g_app_param.flags & APP_FLAG_GYRO_LOOP) && s->gyro.status != GYRO_READY) {
            note("gyro not ready"); break;
        }
        if (!camera_frame_set_running(true)) { note("camera failed"); break; }
        app_control_camera_ready(true);
        app_exchange_request(menu.parent == MENU_MAIN ? REQ_TRACK_START : REQ_TRACK_TUNE);
        tune_active = true;
        last_image = board_time_ms() - TUNE_PREVIEW_PERIOD_MS;
        tune_request_session = s->session_id;
        note("wait for track");
        break;
    case MENU_RUN30:
    case MENU_RUN5:
    case MENU_VOFA:
        if (s->mode != RUN_STATIC_DEBUG) { note("blocked: stop first"); break; }
        vofa_enabled = a == MENU_VOFA;
        if (vofa_enabled) {
            if (!param_valid(&g_app_param)) { note("VOFA: BAD PARAM"); break; }
            if (!s->feedback.valid) { note("VOFA: NO ENCODER"); break; }
            if (g_app_param.debug_speed_mps <= 0) { note("VOFA: SET TARGET"); break; }
        }
        app_exchange_request(vofa_enabled ? REQ_SPEED_DEBUG : a == MENU_RUN5 ? REQ_RUN5 : REQ_RUN30);
        note(vofa_enabled ? "VOFA speed PI" : a == MENU_RUN5 ? "run5: OPEN LOOP" : "run30: OPEN LOOP");
        break;
    case MENU_CAMERA: {
        bool ok=camera_frame_set_running(true);
        app_control_camera_ready(ok);
        note(ok ? "camera starting" : "camera init failed"); break;
    }
    case MENU_STOP: stop_all(s); break;
    case MENU_APPLY_SAVE: {
        AppParam candidate=g_app_param;
        if(s->mode!=RUN_STATIC_DEBUG || (menu.input[0] && !menu_apply_value(&menu,&candidate))) {
            menu.input_error=MENU_INPUT_INVALID; note("bad value / stop"); break;
        }
        if(!save_parameters(&candidate,s)) { menu.input_error=MENU_INPUT_SAVE_ERROR; break; }
        (void)menu_back(&menu);
        break;
    }
    case MENU_SPEED_LPF:
    case MENU_GYRO_TOGGLE:
    case MENU_GYRO_SIGN:
    case MENU_STATE_MSG:
    case MENU_IMG_TX_TOGGLE:
    case MENU_S2_ONLY: {
        AppParam candidate = g_app_param;
        uint32_t flag = a == MENU_SPEED_LPF ? APP_FLAG_SPEED_LPF_OFF :
                        a == MENU_GYRO_TOGGLE ? APP_FLAG_GYRO_LOOP :
                        a == MENU_STATE_MSG ? APP_FLAG_STATE_ONLY :
                        a == MENU_S2_ONLY ? APP_FLAG_S2_ONLY :
                        a == MENU_IMG_TX_TOGGLE ? APP_FLAG_IMG_TX : APP_FLAG_GYRO_INVERT;
        candidate.flags ^= flag;
        if (!save_parameters(&candidate,s))
            break;
        if (flag == APP_FLAG_IMG_TX) {
            if (candidate.flags & APP_FLAG_IMG_TX) {
                /* 图传要图：静止时也把相机打开 */
                if (!camera_frame_set_running(true)) note("camera failed");
                app_control_camera_ready((candidate.flags & APP_FLAG_IMG_TX) != 0);
            } else if (s->mode == RUN_STATIC_DEBUG) {
                (void)camera_frame_set_running(false);
                app_control_camera_ready(false);
            }
        }
        break;
    }
    case MENU_HC06_115200: {
        if (s->mode != RUN_STATIC_DEBUG) { note("stop first"); break; }
        char reply[40];
        if (board_uart3_to_115200(reply, sizeof reply)) {
            AppParam c = g_app_param;
            c.flags &= ~APP_FLAG_UART3_9600;      /* 记住模块已经是 115200 */
            (void)save_parameters(&c, s);
            note("hc06 115200 ok");
        } else {
            note(reply[0] ? reply : "no AT reply");
        }
        break;
    }
    case MENU_REMOTE:
        if (s->mode != RUN_STATIC_DEBUG) { note("stop first"); break; }
        app_exchange_request(REQ_REMOTE);
        note("remote: use app");
        break;
    case MENU_GYRO_ZERO:
        if (s->mode == RUN_STATIC_DEBUG && s->gyro.status == GYRO_READY)
            app_gyro_zero_angle();
        break;
    case MENU_SAVE: (void)save_parameters(&g_app_param,s); break;
    default: break;
    }
}
static void render(const ControlSnapshot *s, uint32_t now) {
    if (menu.page != drawn_page) { clear_screen(); drawn_page = menu.page; }
    if (menu.page != MENU_LIVE && menu.page != MENU_TUNE_IMAGE) line(0, menu_title(&menu));
    char text[40], a[12], b[12];
    if (menu.page == MENU_MAIN) {
        for (unsigned i = 0; i < 3; i++) {
            snprintf(text, sizeof text, "%c%s", i == menu.selected ? '>' : ' ', menu_label(&menu,i));
            styled_line(1+i*2,text,2,i==menu.selected);
        }
        line(7, "U/D OK K1:BACK"); return;
    }
    if (menu.page == MENU_TUNE_IMAGE) {
        if (s->mode == RUN_TUNE_RUNNING) {
            if ((g_app_param.flags & APP_FLAG_GYRO_LOOP) && (now / 1000u) % 2u) {
                menu_float_text(a,sizeof a,s->omega_target_radps);
                menu_float_text(b,sizeof b,s->gyro.rate_radps);
                snprintf(text,sizeof text,"T%.6s M%.6s",a,b);
            } else {
                menu_float_text(a,sizeof a,s->speed_plan_mps);
                if (menu.parent == MENU_MAIN) {
                    snprintf(text,sizeof text,"run %sm/s",a);
                } else {
                    unsigned long tenths=(s->tune_remaining_ms+99u)/100u;
                    snprintf(text,sizeof text,"%lu.%lus %sm/s",tenths/10,tenths%10,a);
                }
            }
            line(0,text);
        } else if (s->mode == RUN_TUNE_WAIT && s->reason == STOP_VISION)
            line(0,"track lost retry");
        else line(0,message);
        draw_tune_element(s);
        return;
    }
    if (menu.page == MENU_GYRO_VIEW) {
        line(1, g_app_param.flags & APP_FLAG_GYRO_LOOP ? "gyro loop ON" : "gyro loop OFF");
        switch (s->gyro.status) {
        case GYRO_READY: line(2, "gyro ready"); break;
        case GYRO_ERROR: line(2, "gyro I2C error"); break;
        case GYRO_STALE: line(2, "gyro stale"); break;
        case GYRO_CALIBRATING:
            snprintf(text,sizeof text,"cal %u/%u",(unsigned)s->gyro.calibration_samples,APP_GYRO_CAL_SAMPLES);
            line(2,text); break;
        default: line(2, "gyro starting"); break;
        }
        menu_float_text(a, sizeof a, s->gyro.status == GYRO_READY ? s->gyro.rate_radps : NAN);
        snprintf(text,sizeof text,"rad/s %s",a); line(3,text);
        menu_float_text(a, sizeof a, s->gyro.status == GYRO_READY ? s->gyro.angle_rad * 57.2957795f : NAN);
        snprintf(text,sizeof text,"deg   %s",a); line(4,text);
        menu_float_text(a, sizeof a, s->omega_target_radps);
        snprintf(text,sizeof text,"ref   %s",a); line(5,text);
        snprintf(text,sizeof text,"I2C max %luus",(unsigned long)s->gyro.read_max_us); line(6,text);
        snprintf(text,sizeof text,"ISR max %luus",(unsigned long)s->control_max_us); line(7,text);
        snprintf(text,sizeof text,"ISR >4ms %lu",(unsigned long)s->overruns); line(8,text);
        line(9,"OK:zero K1:back"); return;
    }
    if (menu.page == MENU_IMAGE) {
        if (now - last_image > 1000) {
            line(1, message);
            if(camera_frame_init_status()) {
                snprintf(text,sizeof text,"camera init E%u",camera_frame_init_status()); line(4,text);
            } else line(4, "no fresh frame");
        }
        snprintf(text, sizeof text, "M%u >back OK/K1", (unsigned)s->mode);
        styled_line(9,text,1,true); return;
    }
    if (menu.page != MENU_KEYPAD) line(1, message);
    if (menu.page == MENU_KEYPAD) {
        menu_value_text(&menu,&g_app_param,a,sizeof a);
        snprintf(text, sizeof text, "old %s", a); line(1, text);
        snprintf(text, sizeof text, "new %s_", menu.input); line(2, text);
        if (menu.input_error) line(1, menu.input_error==MENU_INPUT_SAVE_ERROR?message:"invalid: edit again");
        if (grid_selected != menu.selected) {
            for (unsigned i=0; i<16; i++) {
                if (grid_selected<16 && i!=grid_selected && i!=menu.selected) continue;
                menu_font_cell(4+(i%4)*30,52+(i/4)*18,30,18,
                               menu_label(&menu,i),i==menu.selected);
            }
            grid_selected=menu.selected;
        }
        return;
    } else if (menu.page == MENU_LIVE) {
        snprintf(text,sizeof text,"%s M%u E%u F%u", vofa_enabled ? "VOFA" : "test",
                 (unsigned)s->mode,s->feedback.valid,(unsigned)s->reason); line(0,text);
        menu_float_text(a, sizeof a, s->feedback.speed_mps[0]);
        snprintf(text, sizeof text, "L m/s %s", a); line(2, text);
        menu_float_text(a, sizeof a, s->feedback.speed_mps[1]);
        snprintf(text, sizeof text, "R m/s %s", a); line(3, text);
        menu_float_text(a, sizeof a, s->targets.left_mps);
        menu_float_text(b, sizeof b, s->targets.right_mps);
        snprintf(text, sizeof text, "ref L%s R%s", a, b); line(4, text);
        snprintf(text, sizeof text, "PWM L%ld%% R%ld%%", (long)(s->duty[0]*100), (long)(s->duty[1]*100)); line(5, text);
        styled_line(6, menu.selected == 0 ? ">stop" : " stop",1,menu.selected==0);
        styled_line(7, menu.selected == 1 ? ">back" : " back",1,menu.selected==1);
        return;
    } else {
        unsigned first = menu.selected / 5 * 5;
        for (unsigned row = 0; row < 5; row++) {
            unsigned i = first + row;
            const char *label = menu_label(&menu,i);
            if (menu.page == MENU_CONTROL && !strcmp(label,"speed LPF"))
                label = g_app_param.flags & APP_FLAG_SPEED_LPF_OFF ? "speed LPF OFF" : "speed LPF ON";
            else if (menu.page == MENU_CONTROL && !strcmp(label,"gyro loop"))
                label = g_app_param.flags & APP_FLAG_GYRO_LOOP ? "gyro loop ON" : "gyro loop OFF";
            else if (menu.page == MENU_CONTROL && !strcmp(label,"img tx"))
                label = g_app_param.flags & APP_FLAG_IMG_TX ? "img tx ON" : "img tx OFF";
            else if (menu.page == MENU_CONTROL && !strcmp(label,"state msg"))
                label = g_app_param.flags & APP_FLAG_STATE_ONLY ? "state msg S" : "state msg S+F";
            else if (menu.page == MENU_CONTROL && !strcmp(label,"S2 only"))
                label = g_app_param.flags & APP_FLAG_S2_ONLY ? "S2 only ON" : "S2 only OFF";
            else if (menu.page == MENU_CONTROL && !strcmp(label,"gyro sign"))
                label = g_app_param.flags & APP_FLAG_GYRO_INVERT ? "gyro sign -" : "gyro sign +";
            snprintf(text, sizeof text, "%c%s", i == menu.selected ? '>' : ' ', label);
            styled_line(row + 2,text,1,i==menu.selected);
        }
    }
    line(7, "U/D OK K1:BACK");
}
void debug_view_poll(const ControlSnapshot *s) {
    uint32_t now = board_time_ms();
    MenuPage before = menu.page;
    MenuAction a = menu_key(&menu, board_key_code(), now);
    if (before == MENU_MAIN && menu.page == MENU_PARA && s->mode != RUN_STATIC_DEBUG) {
        menu.page = MENU_MAIN; menu.selected = 1; note("stop before para");
    }
    /* 上位机发起的巡线（遥控页 START）：车上直接切到巡线界面，跟按 start 一样 */
    if (s->app_started && !tune_active &&
        (s->mode == RUN_TUNE_WAIT || s->mode == RUN_TUNE_RUNNING)) {
        menu.parent = MENU_MAIN;
        menu.page = MENU_TUNE_IMAGE;
        menu.selected = 0;
        tune_active = true;
        tune_request_session = s->session_id;
        note("app start");
    }

    if (tune_active && s->session_id != tune_request_session) {
        if (s->mode != RUN_TUNE_RUNNING && s->mode != RUN_TUNE_WAIT) {
            tune_active = false;
            (void)camera_frame_set_running(false);
            app_control_camera_ready(false);
            note(s->reason == STOP_TUNE_DONE ? "tune done" :
                 s->reason == STOP_ENCODER ? "check encoder" :
                 s->reason == STOP_GYRO ? "check gyro" :
                 s->reason == STOP_VISION ? "track lost" :
                 s->reason == STOP_CONFIG ? "check setup" : "tune stopped");
        }
    }
    action(a, s);
    /* VOFA also streams while a start / track tune run is following the path: target vs measured wheel
     * speed shows whether jitter comes from the command (targets) or from the wheel loop (measured). */
    /* UART3 is shared by the picture and VOFA. Both are fed a few bytes per pass and never wait: at 9600 a
     * blocking 20-byte write would cost ~20 ms of the main loop. A picture has priority; VOFA resumes after it. */
    {
        uint16_t rseq = 0;
        uint8_t ridx = 0;
        if (board_uart3_take_retry(&rseq, &ridx))
            (void)image_tx_resend(&img_tx, rseq, ridx);
    }
    if (image_tx_busy(&img_tx))
        (void)image_tx_pump(&img_tx, board_uart3_tx_ready, board_uart3_put, 16, now);
    else if (msg_count) {
        const char *cur = msg_q[msg_head];
        uint8_t len = (uint8_t)strlen(cur);
        while (msg_pos < len && board_uart3_tx_ready())
            board_uart3_put((uint8_t)cur[msg_pos++]);
        if (msg_pos >= len) {
            msg_pos = 0;
            msg_head = (uint8_t)((msg_head + 1) % MSG_SLOTS);
            msg_count--;
        }
    }
    else
        while (vofa_pos < vofa_len && board_uart3_tx_ready())
            board_uart3_put(vofa_buf[vofa_pos++]);
    /* The link is fixed at 9600 (~960 B/s): mute VOFA whenever img tx is on so pictures get it all. */
    bool img_tx_on = (g_app_param.flags & APP_FLAG_IMG_TX) != 0;
    /* VOFA 只在 control→vofa 测试模式里发；正常跑车时链路留给状态回传。 */
    bool stream = vofa_enabled && !image_tx_busy(&img_tx) && !img_tx_on;
    vofa_streaming = stream;   /* 给状态回传判断用：VOFA 在发时不要插文本 */
    if (stream && vofa_pos >= vofa_len && now - last_vofa >= APP_VOFA_PERIOD_MS) {
        last_vofa = now;
        vofa_pack(s, vofa_buf);
        vofa_len = sizeof vofa_buf;
        vofa_pos = 0;
    }
    if (now - last_screen >= 100 || menu.page != drawn_page) {
        last_screen = now; render(s, now);
    }
}
void debug_view_frame(const FrameView *f, const ControlSnapshot *s, const VisionPoint preview[3],
                      VisionElementDebug element_debug) {
    uint32_t now = board_time_ms();
    /* Pictures only while start is running (main-menu start, not track tune) and the control toggle is on. */
    /* 图传开关打开就发图，静止、遥控、巡线都一样：手机上随时能看到摄像头画面。 */
    if ((g_app_param.flags & APP_FLAG_IMG_TX) != 0) {
        if (image_tx_due(&img_tx, now, g_app_param.img_period_s) &&
            image_tx_begin(&img_tx, f->pixels, f->width, f->height, f->stride, now)) {
            /* 图片优先且不可打断：积压的旧状态消息直接丢弃，等这张发完再说 */
            msg_head = msg_count = msg_pos = 0;
        }
    } else
        image_tx_rearm(&img_tx);
    bool tune_preview = menu.page == MENU_TUNE_IMAGE && tune_active &&
        (s->mode == RUN_TUNE_WAIT || s->mode == RUN_TUNE_RUNNING) &&
        now - last_image >= TUNE_PREVIEW_PERIOD_MS;
    if (menu.page == MENU_IMAGE || tune_preview) {
        last_image = now;
        if (menu.page != drawn_page) { clear_screen(); drawn_page = menu.page; }
        menu_display_camera(f->pixels, f->width, f->height, f->stride);
        /* 视觉主找线中心：在显示的图像上 x=MCenter 处画一条红色竖线。 */
        {
            int center = (int)(g_app_param.vision_center_px + .5f);
            if (center < 0) center = 0;
            else if (center >= (int)f->width) center = (int)f->width - 1;
            const int crop = ((int)f->width - (int)MENU_DISPLAY_WIDTH) / 2;
            const int cx = center - crop;
            if (cx >= 0 && cx < (int)MENU_DISPLAY_WIDTH)
                menu_display_line((uint16_t)cx, 16, (uint16_t)cx, 135, 0xf800);
        }
        if (tune_preview && preview) {
            int crop=(f->width-MENU_DISPLAY_WIDTH)/2;
            for (unsigned i=0;i<3;i++) {
                int x=preview[i].x-crop, y=preview[i].y+16;
                if (x<0 || x>=128 || y>=136) continue;
                menu_display_line(x>1?x-2:0,y,x<126?x+2:127,y,0xf800);
                menu_display_line(x,y>17?y-2:16,x,y<134?y+2:135,0xf800);
            }
        }
        if (tune_preview) {
            tune_element = element_debug;
            draw_tune_element(s);
        }
        for(unsigned row=1;row<9;row++) row_valid[row] = false;
    }
}
