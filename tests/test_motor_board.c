#include "app_runtime.h"
#include "zf_common_headfile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
AppParam g_app_param;
static uint32_t physical_duty[2];
static uint8_t physical_phase[2];
static uint16_t raw[2];
static uint32_t duty_at_phase_change[2]; /* PWM duty when PH last changed: must be 0 */
static unsigned phase_changes[2];
/* Bench observation: PE9 drives physical right, PE14 drives physical left. */
void pwm_set_duty(int channel,uint32_t duty) {
    assert(channel==TIM1_PWM_MAP3_CH1_E9 || channel==TIM1_PWM_MAP3_CH4_E14);
    physical_duty[channel==TIM1_PWM_MAP3_CH1_E9 ? SIDE_RIGHT : SIDE_LEFT]=duty;
}
void pwm_init(int channel,uint32_t hz,uint32_t duty) { assert(hz==20000); pwm_set_duty(channel,duty); }
void gpio_set_level(int pin,uint8_t level) {
    assert(pin==E11 || pin==E13);
    SideId side=pin==E11 ? SIDE_RIGHT : SIDE_LEFT;
    if(physical_phase[side]!=level) { duty_at_phase_change[side]=physical_duty[side]; phase_changes[side]++; }
    physical_phase[side]=level;
}
void gpio_init(int pin,int dir,uint8_t level,int mode) {
    (void)dir; (void)mode;
    if(pin==E9 || pin==E14) assert(level==0);
    else gpio_set_level(pin,level);
}
void board_encoder_init(void) {}
uint16_t board_encoder_raw16(SideId side) { return raw[side]; }
int main(void) {
    param_defaults(&g_app_param);
    g_app_param.duty_limit = .25f; /* these checks were written for the old 25% limit */
    g_app_param.wheel_left_m=g_app_param.wheel_right_m=.0337f;
    g_app_param.track_m=.1666f;
    g_app_param.counts_left=g_app_param.counts_right=2048;
    motor_init_zero();
    assert(physical_duty[0]==0 && physical_duty[1]==0);
    motor_apply_forward(.25f,0);
    assert(physical_duty[SIDE_LEFT]==2500 && physical_duty[SIDE_RIGHT]==0);
    motor_apply_forward(0,.1f);
    assert(physical_duty[SIDE_LEFT]==0 && physical_duty[SIDE_RIGHT]==1000);
    board_motor_write_ph(SIDE_LEFT,true);
    assert(physical_phase[SIDE_LEFT]==1 && physical_phase[SIDE_RIGHT]==0);
    board_motor_write_ph(SIDE_LEFT,false); board_motor_write_ph(SIDE_RIGHT,true);
    assert(physical_phase[SIDE_LEFT]==0 && physical_phase[SIDE_RIGHT]==1);
    motor_brake_zero(); assert(physical_duty[0]==0 && physical_duty[1]==0);
    /* Reverse torque: PH flips only with the enable low, the duty is the brake duty, limited by duty_limit. */
    motor_init_zero(); /* back to the real forward levels after the manual PH toggles above */
    uint8_t forward_phase[2]={physical_phase[0],physical_phase[1]};
    motor_apply_forward(.2f,.2f);
    unsigned changes=phase_changes[SIDE_LEFT];
    motor_apply(0,.2f,.15f,0);
    assert(physical_phase[SIDE_LEFT]!=forward_phase[SIDE_LEFT] && physical_phase[SIDE_RIGHT]==forward_phase[SIDE_RIGHT]);
    assert(physical_duty[SIDE_LEFT]==1500 && physical_duty[SIDE_RIGHT]==2000);
    assert(phase_changes[SIDE_LEFT]==changes+1 && duty_at_phase_change[SIDE_LEFT]==0);
    motor_apply(0,0,.9f,0);
    assert(physical_duty[SIDE_LEFT]==2500 && phase_changes[SIDE_LEFT]==changes+1); /* clamped, no extra flip */
    motor_apply(.2f,0,0,0);
    assert(physical_phase[SIDE_LEFT]==forward_phase[SIDE_LEFT] && duty_at_phase_change[SIDE_LEFT]==0);
    assert(physical_duty[SIDE_LEFT]==2000);
    motor_apply(0,0,.2f,.2f);
    motor_brake_zero(); /* zero output also returns both bridges to the forward direction */
    assert(physical_duty[0]==0 && physical_duty[1]==0);
    assert(physical_phase[0]==forward_phase[0] && physical_phase[1]==forward_phase[1]);
    motor_apply(.2f,.2f,0,0); motor_apply(NAN,.1f,0,0);
    assert(physical_duty[0]==0 && physical_duty[1]==0);
    motor_apply(.2f,.2f,0,0); motor_apply(-.1f,.1f,0,0);
    assert(physical_duty[0]==0 && physical_duty[1]==0);
    motor_apply(.2f,.2f,0,0); motor_apply(.1f,.1f,NAN,0);
    assert(physical_duty[0]==0 && physical_duty[1]==0);
    assert(side_encoder_init()); raw[0]=(uint16_t)-20; raw[1]=40;
    SideFeedback feedback; assert(side_encoder_sample(.005f,5,&feedback));
    assert(feedback.delta[0]==20 && feedback.delta[1]==40);
    assert(feedback.speed_mps[0]>0 && feedback.speed_mps[1]>feedback.speed_mps[0]);
    float instant = feedback.rolling_m[0] / .005f;
    assert(fabsf(feedback.speed_mps[0]-instant/6)<.0001f);
    g_app_param.flags |= APP_FLAG_SPEED_LPF_OFF;
    raw[0]=(uint16_t)-40; raw[1]=80;
    assert(side_encoder_sample(.005f,10,&feedback));
    assert(fabsf(feedback.speed_mps[0]-instant)<.0001f);
    assert(fabsf(feedback.speed_mps[1]-2*instant)<.0001f);
    assert(feedback.count[0]==40 && feedback.count[1]==80);
    /* 6 m/s on one wheel (580 counts in 5 ms) is above the settable maximum but a real speed: still valid. */
    raw[0]=(uint16_t)(-40-580);
    assert(side_encoder_sample(.005f,12,&feedback) && feedback.valid && fabsf(feedback.speed_mps[0]-6.0f)<.05f);
    /* A 7.5 m/s step is real (above the old 5 m/s limit, below the 16 m/s fault limit). */
    raw[0]=(uint16_t)(-40-580-725);
    assert(side_encoder_sample(.005f,13,&feedback) && feedback.valid);
    /* 1800 more counts in 5 ms is 18.6 m/s: beyond the fault limit, so the feedback is invalid. */
    raw[0]=(uint16_t)(-40-580-725-1800);
    assert(!side_encoder_sample(.005f,15,&feedback)); /* Raw overspeed protection. */
    puts("PASS: selectable speed LPF and real motor output port maps physical sides, PH, zero output, and encoder signs");
    return 0;
}
