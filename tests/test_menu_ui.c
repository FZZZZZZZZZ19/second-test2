#include "image_tx.h"
#include "app_runtime.h"
#include "maintenance.h"
#include "menu_display.h"
#include "menu_font.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
AppParam g_app_param;
uint8_t mt9v03x_image[120][188];
volatile uint8_t mt9v03x_finish_flag;
static uint32_t now, requests;
static uint8_t key=7, record[APP_PARAM_RECORD_BYTES];
static ControlSnapshot s;
static unsigned resumes, images, saves, packets;
static unsigned gyro_resets;
static bool capture, save_ok=true;
static int camera_error;
static unsigned char screen[160][128];
static unsigned rgb_tiles, grid_cells, red_lines;
BoardIrqToken board_irq_save(void) { return 0; }
void board_irq_restore(BoardIrqToken t) { (void)t; }
void board_memory_barrier(void) {}
uint32_t board_time_ms(void) { return now; }
void board_clock_init(void) { now=0; }
uint8_t board_key_code(void) { return key; }
bool board_camera_stop(void) { capture=false; return true; }
bool board_camera_start(void) { capture=true; resumes++; return true; }
int mt9v03x_init(void) { return camera_error; }
void app_exchange_request(uint32_t r) { requests |= r; }
void app_exchange_read_control(ControlSnapshot *out) { *out=s; }
void app_control_init(void) {}
void app_control_camera_ready(bool ok) { (void)ok; }
void app_gyro_zero_angle(void) { gyro_resets++; }
bool side_encoder_init(void) { return true; }
void motor_brake_zero(void) {}
bool param_store_save(const AppParam *p) { assert(maintenance_save_check(&s,p)==MAINT_OK); saves++; return save_ok && param_encode(p,saves,record); }
void menu_display_init(void) {}
void tft180_set_dir(int d) { (void)d; }
void tft180_set_font(int f) { assert(f==1); }
void menu_display_clear(void) { memset(screen,255,sizeof screen); }
void tft180_set_color(uint16_t pen,uint16_t bg) { assert(pen==0 && bg==0xffff); }
void menu_display_rgb(uint16_t x,uint16_t y,const uint16_t *p,uint16_t w,uint16_t h,uint16_t dw,uint16_t dh,uint8_t color_mode) {
    assert(x+dw<=128 && y+dh<=160 && w==8 && h==16 && color_mode==0);
    if(dw==30 && dh==18) {
        assert(x>=4 && x+dw<=124 && y>=52 && y+dh<=124);
        grid_cells++;
    }
    rgb_tiles++;
    for(unsigned j=0;j<dh;j++)for(unsigned i=0;i<dw;i++) screen[y+j][x+i]=p[(j*h/dh)*w+i*w/dw]==0?0:255;
}
void menu_display_line(uint16_t x,uint16_t y,uint16_t x2,uint16_t y2,uint16_t color) {
    assert(x<128 && x2<128 && y<160 && y2<160 && (x==x2 || y==y2));
    if(color==0xf800) red_lines++;
    for(unsigned j=y;j<=y2;j++)for(unsigned i=x;i<=x2;i++) screen[j][i]=color?255:0;
}
static void snapshot(const char *path) {
    FILE *f=fopen(path,"wb"); assert(f); fprintf(f,"P5\n128 160\n255\n");
    assert(fwrite(screen,1,sizeof screen,f)==sizeof screen); fclose(f);
}
static void assert_text_row(unsigned y, const char *text, bool selected) {
    unsigned char actual[16][128];
    memcpy(actual,screen[y],sizeof actual);
    menu_font_text(y,text,1,selected);
    assert(memcmp(actual,screen[y],sizeof actual)==0);
}
static void assert_tune_element_row(const char *text) {
    assert_text_row(144,text,true);
}
void tft180_show_string(uint16_t x,uint16_t y,const char *text) { assert(x<160 && y<128 && strlen(text)<=26); }
void menu_display_camera(const uint8_t *p,uint16_t w,uint16_t h,uint16_t stride) {
    assert(p && w==APP_WIDTH && h==APP_HEIGHT && stride==APP_WIDTH); images++;
}
void uart_write_buffer(int uart,const uint8_t *p,unsigned len) {
    assert(uart==3 && len==20 && p[18]==0x80 && p[19]==0x7f);
    if(s.mode==RUN_DUTY_DEBUG) for(unsigned i=0;i<4;i++) {
        float v; memcpy(&v,p+i*4,4);
        assert(i%2?(s.feedback.valid?v==s.feedback.speed_mps[i/2]:isnan(v)):v==g_app_param.debug_speed_mps);
    }
    packets++;
}
static uint8_t uart_log[400000]; static size_t uart_n;
bool board_uart3_tx_ready(void) { return true; }
bool board_uart3_to_115200(char *reply, unsigned size) { (void)reply; (void)size; return false; }
bool board_uart3_take_retry(uint16_t *seq, uint8_t *index) { (void)seq; (void)index; return false; }
void board_uart3_put(uint8_t b) { if (uart_n < sizeof uart_log) uart_log[uart_n++] = (uint8_t)b; }
static unsigned vofa_count(void) {
    unsigned n = 0;
    for (size_t i = 0; i + 3 < uart_n; i++)
        if (!uart_log[i] && !uart_log[i+1] && uart_log[i+2] == 0x80 && uart_log[i+3] == 0x7f) n++;
    return n;
}
/* 每张图由 IMG_TX_CHUNKS 个块组成；数块的 idx==0 就是张数。 */
static unsigned image_count(void) {
    unsigned n = 0;
    for (size_t i = 0; i + 11 < uart_n; i++)
        if (uart_log[i] == 0xAA && uart_log[i+1] == 0x55 && uart_log[i+2] == 0x49 &&
            uart_log[i+3] == 0x4D && uart_log[i+11] == 0) n++;
    return n;
}
void pit_disable(int timer) { assert(timer==6); }
void pit_ms_init(int timer,unsigned period) { assert(timer==6 && period==5); }
static void poll(unsigned dt) { now+=dt; debug_view_poll(&s); }
static void way(uint8_t code) { key=code; poll(1); poll(40); key=7; poll(1); poll(40); }
static void click(void) { way(4); }
static void hold(void) { way(1); }
static void back(void) { way(3); }
int main(void) {
    FrameView no_frame;
    camera_error=1; assert(!camera_frame_init() && camera_frame_init_status()==1);
    assert(!camera_frame_acquire(&no_frame));
    camera_error=0; assert(camera_frame_set_running(true) && camera_frame_init_status()==0);
    param_defaults(&g_app_param); s.mode=RUN_STATIC_DEBUG; s.feedback.delta[1]=-6;
    assert(camera_frame_init()); assert(camera_frame_set_running(false)); debug_view_init(); poll(100);
    snapshot("build/host/menu-main.pgm");
    assert(screen[16][0]==0 && screen[48][0]==255); /* selected row is inverted */
    unsigned tiles_before=rgb_tiles; poll(100); assert(rgb_tiles==tiles_before); /* static UI does not repaint */
    hold(); assert(capture && requests==REQ_TRACK_START);
    assert_tune_element_row("state - ok");
    requests=0; s.mode=RUN_TUNE_WAIT; s.session_id++; poll(5);
    assert(capture && requests==0);
    s.mode=RUN_TUNE_RUNNING; s.speed_plan_mps=1.0f; poll(100);
    assert_text_row(0,"run 1.000m/s",false);
    unsigned run_packets=vofa_count(); for(int k=0;k<3;k++) poll(60);
    assert(vofa_count()>run_packets); /* a run streams VOFA too */
    mt9v03x_image[0][0]=11; mt9v03x_image[119][187]=59;
    mt9v03x_image[0][29]=255; mt9v03x_image[0][30]=17;
    mt9v03x_image[0][157]=23; mt9v03x_image[0][158]=255;
    mt9v03x_image[119][30]=31; mt9v03x_image[119][157]=47;
    mt9v03x_finish_flag=1; camera_frame_on_done_isr();
    FrameView f; VisionPoint v[3]={{30,0},{157,119},{158,60}}; assert(camera_frame_acquire(&f));
    assert(f.width==188 && f.height==120 && f.stride==188);
    assert(f.pixels[0]==11 && f.pixels[30]==17);
    assert(f.pixels[157]==23 && f.pixels[158]==255 && f.pixels[119*188+30]==31 && f.pixels[120*188-1]==59);
    mt9v03x_image[0][30]=55; mt9v03x_finish_flag=1; camera_frame_on_done_isr();
    assert(f.pixels[0]==11 && f.pixels[30]==17); /* owned frame stays stable */
    debug_view_frame(&f,&s,v,(VisionElementDebug){4,11,true});
    assert(images==1 && red_lines==5); /* 4 preview marks + the MCenter vertical line */
    assert_tune_element_row("state 4 flag 11");
    FrameView next_frame=f; next_frame.frame_id++;
    poll(33); debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    assert(images==1); /* Main-menu start uses track tune's preview period. */
    poll(67); debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    assert(images==2);
    /* Bluetooth picture: nothing while the toggle is off; with it on, start sends one picture per period
     * through UART3 (16 bytes per poll at most). The link negotiated 115200, so VOFA keeps running between
     * picture is muted to VOFA: at the fixed 9600 the pictures own the link. */
    unsigned images_before = image_count();
    debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    for(unsigned i=0;i<20;i++) poll(1);
    assert(image_count() == images_before);                      /* toggle off: no pictures */
    g_app_param.flags |= APP_FLAG_IMG_TX;
    debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    for(unsigned i=0;i<1200;i++) poll(1);                         /* 260 polls x 16 bytes covers one chunked frame */
    assert(image_count()==images_before+1);
    unsigned vofa_before=vofa_count(); for(int k=0;k<3;k++) poll(60);
    assert(vofa_count()==vofa_before);                           /* 9600: VOFA is muted while img tx is on */
    poll((unsigned)(g_app_param.img_period_s*1000.0f)+50);       /* wait out the period */
    debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    for(unsigned i=0;i<1200;i++) poll(1);
    assert(image_count()==images_before+2);
    g_app_param.flags &= ~APP_FLAG_IMG_TX;
    poll((unsigned)(g_app_param.img_period_s*1000.0f)+150); debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    for(unsigned i=0;i<20;i++) poll(1);
    assert(image_count()==images_before+2);                      /* toggle off: no more pictures */
    unsigned vofa_off=vofa_count(); for(int k=0;k<3;k++) poll(60); /* queue, then send the next pass */
    assert(vofa_count()>vofa_off); /* VOFA returns */
    unsigned restarts=resumes; camera_frame_release(f.frame_id);
    assert(capture && resumes==restarts); /* no per-frame DMA reset */
    back(); assert(!capture && (requests&REQ_HALT));
    unsigned count=resumes; camera_frame_on_done_isr(); assert(!camera_frame_acquire(&f) && count==resumes);
    s.mode=RUN_STATIC_DEBUG; requests=0;
    click(); hold(); snapshot("build/host/menu-para.pgm"); /* para */
    hold(); for(unsigned j=0;j<5;j++) click(); hold(); /* drive -> lat accel */
    assert(grid_cells>=16); snapshot("build/host/menu-keypad.pgm");
    unsigned tile_count=rgb_tiles; poll(100); assert(tile_count==rgb_tiles);
    way(6); poll(100); assert(rgb_tiles>tile_count); /* grid selection repaint */
    way(2); way(1); /* input 1 */
    way(6); way(6); way(6); /* DEL */
    way(4); way(4); way(4); way(2); /* SAVE */
    way(1); /* save -> drive */
    assert(g_app_param.lat_accel_mps2==1);
    hold(); /* reopen lat accel, input 2 and SAVE */
    way(6); way(1); way(4); way(4); way(4); way(6);
    save_ok=false; unsigned attempts=saves;
    way(1); assert(saves==attempts+1 && g_app_param.lat_accel_mps2==1); /* failure leaves RAM unchanged */
    snapshot("build/host/menu-save-error.pgm");
    save_ok=true; poll(600); attempts=saves;
    key=1; poll(1); poll(40);
    assert(saves==attempts+1 && g_app_param.lat_accel_mps2==2);
    poll(1500); assert(saves==attempts+1); /* held center cannot save or enter again after clock reset */
    key=7; poll(1); poll(40);
    AppParam from_save; uint32_t saved_seq;
    assert(param_decode(record,&from_save,&saved_seq) && from_save.lat_accel_mps2==2);
    hold(); way(1); back(); /* type but KEY1 cancels */
    assert(g_app_param.lat_accel_mps2==2 && saves==attempts+1);
    back(); click(); click(); click(); hold(); /* drive -> para -> camera calibration */
    snapshot("build/host/menu-camera-cal.pgm");
    for(unsigned j=0;j<7;j++) { click(); }
    hold(); /* ground_h7 */
    way(6); way(6); way(6); way(4); way(4); way(1); /* negative sign */
    way(4); way(2); way(2); way(2); way(1); /* decimal point */
    way(6); for(unsigned j=0;j<5;j++) { way(1); } /* zeros */
    way(5); way(5); way(5); way(2); way(1); /* 1 */
    way(4); way(4); way(4); way(6); way(6); way(1); /* SAVE */
    assert(fabsf(g_app_param.ground_h7+.000001f)<1e-12f);
    hold(); snapshot("build/host/menu-camera-value.pgm"); back(); back(); /* keypad -> camera calib -> para */
    attempts=saves; click(); hold(); assert(saves==attempts+1); /* para -> save to flash */
    AppParam loaded; uint32_t sequence;
    assert(param_decode(record,&loaded,&sequence) && param_valid(&loaded) && fabsf(loaded.ground_h7+.000001f)<1e-12f);
    way(5); way(5); hold(); /* para hardware */
    snapshot("build/host/menu-hardware.pgm");
    hold(); /* wheel track keyboard: enter 300 mm */
    way(6); way(6); way(1); way(2); way(2); way(4); way(4); way(4); way(6);
    way(1); way(1); way(6); way(1); /* SAVE */
    assert(fabsf(g_app_param.track_m-.3f)<1e-6f);
    click(); click(); click(); hold(); back(); /* wheel track edit cancellation preserves cursor */
    snapshot("build/host/menu-hardware-back.pgm");
    back(); back(); /* hardware -> para(hardware), para -> main(para) */
    g_app_param.wheel_left_m=0; /* unmeasured geometry */
    click(); hold(); /* main control */
    click(); click(); hold(); /* Invalid configuration cannot start VOFA or run30. */
    assert(!(requests&(REQ_RUN30|REQ_SPEED_DEBUG)));
    poll(100);
    snapshot("build/host/menu-vofa-blocked.pgm");
    back(); /* KEY1 live back stops -> control */
    s.mode=RUN_STATIC_DEBUG; s.duty[0]=s.duty[1]=0; requests=0;
    g_app_param.wheel_left_m=g_app_param.wheel_right_m=.06f;
    g_app_param.track_m=.15f; g_app_param.counts_left=g_app_param.counts_right=100;
    g_app_param.debug_speed_mps=.1f; s.feedback.valid=true;
    hold(); assert(requests&REQ_SPEED_DEBUG);
    for(int k=0;k<3;k++) { poll(60); }
    assert(vofa_count()>0); snapshot("build/host/menu-live.pgm");
    back(); unsigned count_pk=vofa_count(); poll(100); assert(vofa_count()==count_pk && !capture);
    s.mode=RUN_STATIC_DEBUG; s.feedback.delta[0]=1; s.feedback.speed_mps[0]=0;
    click(); hold(); /* control -> VOFA target keyboard */
    way(4); way(4); way(4); way(1); /* decimal point */
    way(5); way(5); way(5); way(6); way(1); /* 2 */
    way(4); way(4); way(4); way(6); way(1); /* SAVE .2 despite idle count jitter */
    assert(fabsf(g_app_param.debug_speed_mps-.2f)<1e-6f);
    assert(param_decode(record,&loaded,&sequence) && loaded.debug_speed_mps==g_app_param.debug_speed_mps);
    requests=0; click(); click(); hold(); /* target -> stop -> run 5 */
    assert((requests&REQ_RUN5) && !(requests&(REQ_RUN30|REQ_SPEED_DEBUG)));
    back(); assert(requests&REQ_HALT);
    requests=0; click(); hold(); /* run 5 -> track tune */
    assert(capture && requests==REQ_TRACK_TUNE);
    assert_tune_element_row("state - ok");
    s.stamp_ms++; poll(5); /* An unrelated tick does not acknowledge the request. */
    assert(capture);
    s.mode=RUN_TUNE_WAIT; s.session_id++; poll(5);
    assert(capture);
    unsigned tune_images=images, tune_red_lines=red_lines;
    debug_view_frame(&f,&s,v,(VisionElementDebug){4,11,true});
    assert(images==tune_images+1 && red_lines==tune_red_lines+5);
    assert_tune_element_row("state 4 flag 11");
    s.mode=RUN_TUNE_RUNNING; s.stamp_ms++; s.tune_remaining_ms=3500; poll(5);
    debug_view_frame(&f,&s,v,(VisionElementDebug){2,3,true});
    assert(images==tune_images+1); /* Throttled preview. */
    assert_tune_element_row("state 4 flag 11");
    poll(100); debug_view_frame(&next_frame,&s,v,(VisionElementDebug){2,3,true});
    assert(images==tune_images+2);
    assert_text_row(0,"3.5s 1.000m/s",false);
    assert_tune_element_row("state 2 flag 3");
    unsigned retry_resumes=resumes;
    s.mode=RUN_TUNE_WAIT; s.reason=STOP_VISION; s.session_id++; poll(100);
    assert(capture && resumes==retry_resumes);
    s.mode=RUN_STATIC_DEBUG; s.reason=STOP_TUNE_DONE; s.stamp_ms++; poll(5);
    assert(!capture);
    poll(100); debug_view_frame(&next_frame,&s,v,(VisionElementDebug){0});
    assert(images==tune_images+2);
    assert_tune_element_row("state 2 flag 3");
    back(); assert(requests&REQ_HALT);
    click(); hold(); /* track tune -> speed LPF */
    assert(g_app_param.flags & APP_FLAG_SPEED_LPF_OFF);
    assert(param_decode(record,&loaded,&sequence) && (loaded.flags & APP_FLAG_SPEED_LPF_OFF));
    hold(); assert(!(g_app_param.flags & APP_FLAG_SPEED_LPF_OFF));
    click(); hold(); /* speed LPF -> gyro loop */
    assert(g_app_param.flags & APP_FLAG_GYRO_LOOP);
    assert(param_decode(record,&loaded,&sequence) && (loaded.flags & APP_FLAG_GYRO_LOOP));
    click(); hold(); /* gyro view */
    hold(); assert(gyro_resets==0);
    s.gyro.status=GYRO_READY;
    hold(); assert(gyro_resets==1);
    back(); click(); hold(); /* gyro sign */
    assert(param_decode(record,&loaded,&sequence) && (loaded.flags & APP_FLAG_GYRO_INVERT));
    puts("PASS: real UI start and track tune, frame pause/resume, save/reload, VOFA guard/start/stop, render bounds");
    return 0;
}
