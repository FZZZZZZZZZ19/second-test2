/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "app_runtime.h"
#include <math.h>
static bool reversed[SIDE_COUNT];
/* Direction changes only with the enable low, so the bridge never reverses under PWM. */
static void set_direction(SideId side, bool reverse) {
    if (reversed[side] == reverse)
        return;
    board_motor_write_en(side, 0);
    board_motor_set_reverse(side, reverse);
    reversed[side] = reverse;
}
void motor_init_zero(void) {
    reversed[SIDE_LEFT] = reversed[SIDE_RIGHT] = false;
    (void)board_motor_init_zero();
}
void motor_brake_zero(void) {
    board_motor_write_en(SIDE_LEFT, 0);
    board_motor_write_en(SIDE_RIGHT, 0);
    set_direction(SIDE_LEFT, false);
    set_direction(SIDE_RIGHT, false);
}
/* drive: forward duty per side. brake: duty applied against the motion (0 = none, the normal case). */
void motor_apply(float left, float right, float brake_left, float brake_right) {
    float drive[SIDE_COUNT] = {left, right}, brake[SIDE_COUNT] = {brake_left, brake_right};
    for (unsigned i = 0; i < SIDE_COUNT; i++)
        if (!isfinite(drive[i]) || !isfinite(brake[i]) || drive[i] < 0 || brake[i] < 0) {
            motor_brake_zero();
            return;
        }
    float limit = g_app_param.duty_limit;
    for (unsigned i = 0; i < SIDE_COUNT; i++) {
        bool reverse = brake[i] > 0;
        float duty = app_clamp(reverse ? brake[i] : drive[i], 0, limit);
        set_direction((SideId)i, reverse);
        board_motor_write_en((SideId)i, (uint32_t)(duty * 10000 + .5f));
    }
}
void motor_apply_forward(float left, float right) {
    motor_apply(left, right, 0, 0);
}
