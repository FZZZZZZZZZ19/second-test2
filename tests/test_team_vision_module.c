#include "A_vision/vision_all.h"
#include "pursuit.h"
#include "vehicle_calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t pixels[APP_HEIGHT][APP_WIDTH + 4];

static void stripe(unsigned center) {
    memset(pixels, 15, sizeof pixels);
    for (unsigned y = 0; y < APP_HEIGHT; y++)
        memset(&pixels[y][center - 5], 220, 11);
}

/* Straight up from the bottom to row 85, then bending right by one pixel per two rows. */
static void bend_right(void) {
    memset(pixels, 15, sizeof pixels);
    for (unsigned y = 0; y < APP_HEIGHT; y++) {
        unsigned bend = y < 85 ? (85 - y) / 2 : 0;
        if (bend > 35) bend = 35;
        memset(&pixels[y][107 + bend], 220, 11);
    }
}

int main(void) {
    AppParam params;
    param_defaults(&params);
    FrameView frame = {&pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 1, 100};
    VisionOutput out;
    VisionPoint preview[3];
    PursuitOutput pursuit;

    /* A straight stripe right of the car: a path that starts at the vehicle and leans right. */
    stripe(112);
    team_vision_reset();
    assert(team_vision_step(&frame, &params, 9, &out, preview));
    assert(out.valid && !out.reused_path);
    assert(out.element_debug.available && out.element_debug.state == 0 && out.element_debug.flag == 1);
    assert(pixels[0][112] == 220 && pixels[0][0] == 15); /* the frame is never modified */
    assert(out.session_id == 9 && out.frame_id == 1 && out.capture_ms == 100);
    assert(out.path_count >= 3 && out.path_count <= VISION_PATH_MAX);
    assert(out.path_x[0] == 0 && out.path_z[0] == 0);
    for (unsigned i = 1; i < out.path_count; i++)
        assert(out.path_z[i] > out.path_z[i - 1] - 1e-4f); /* heads forward */
    assert(out.path_x[out.path_count - 1] > 0);
    for (unsigned i = 0; i < 3; i++)
        assert(preview[i].x < APP_WIDTH && preview[i].y < APP_HEIGHT);
    assert(pursuit_step(&out, &params, 0, &pursuit));
    assert(pursuit.curvature > 0 && pursuit.speed_mps >= params.speed_min_mps);
    float straight_aim_x = pursuit.aim_x;

    /* A line leaning to the left gives the opposite sign. */
    stripe(76);
    frame.frame_id++;
    team_vision_reset();
    assert(team_vision_step(&frame, &params, 9, &out, NULL));
    assert(pursuit_step(&out, &params, 0, &pursuit) && pursuit.curvature < 0);

    /* The far bend steers the car more than the straight stripe does. */
    bend_right();
    frame.frame_id++;
    team_vision_reset();
    assert(team_vision_step(&frame, &params, 9, &out, NULL));
    assert(pursuit_step(&out, &params, 0, &pursuit));
    assert(pursuit.aim_x != straight_aim_x);

    /* The line disappears: vision keeps its last one and says so; there is no path to follow. */
    stripe(112);
    team_vision_reset();
    frame.frame_id++;
    assert(team_vision_step(&frame, &params, 9, &out, NULL) && out.valid);
    memset(pixels, 0, sizeof pixels);
    frame.frame_id++;
    assert(!team_vision_step(&frame, &params, 9, &out, NULL));
    assert(!out.valid && out.reused_path && out.path_count == 0);
    assert(out.element_debug.available && out.element_debug.flag == 0);
    assert(!pursuit_step(&out, &params, 0, &pursuit));
    team_vision_reset();
    assert(!team_vision_step(&frame, &params, 9, &out, NULL) && !out.valid && !out.reused_path);
    assert(!out.element_debug.available);

    /* Bad calibration fails the projection but the classification is still reported. */
    stripe(112);
    frame.frame_id++;
    params.ground_h0 = NAN;
    assert(!team_vision_step(&frame, &params, 9, &out, NULL) && !out.valid);
    assert(out.element_debug.available);
    param_defaults(&params);
    frame.stride = 128;
    assert(!team_vision_step(&frame, &params, 9, &out, NULL));
    assert(!team_vision_step(NULL, &params, 9, &out, NULL) && !team_vision_step(&frame, NULL, 9, &out, NULL));
    assert(!team_vision_step(&frame, &params, 9, NULL, NULL));
    /* Element edge detection for the roundabout-exit kick (state 4 = exit). */
    uint8_t prev = 0;
    VisionElementDebug none = {0}, e3 = {3, 1, true}, e4 = {4, 1, true}, e0 = {0, 1, true};
    assert(!vision_element_entered(&prev, &e3, 4) && prev == 3);
    assert(!vision_element_entered(&prev, &none, 4) && prev == 3);   /* no element info: nothing changes */
    assert(vision_element_entered(&prev, &e4, 4) && prev == 4);      /* 3 -> 4: the edge */
    assert(!vision_element_entered(&prev, &e4, 4));                  /* staying in 4: no repeat */
    assert(!vision_element_entered(&prev, &e0, 4) && prev == 0);
    assert(vision_element_entered(&prev, &e4, 4));                   /* leaving and entering again kicks again */
    assert(!vision_element_entered(&prev, &e3, 4));
    /* The look-ahead speed holds its last good value while the encoder feedback is invalid. */
    SideFeedback fb = {.valid = true, .speed_mps = {4.0f, 5.0f}};
    float held = 0;
    assert(vision_speed_now(&fb, &held) == 4.5f && held == 4.5f);
    fb.valid = false; fb.speed_mps[0] = fb.speed_mps[1] = 99;
    assert(vision_speed_now(&fb, &held) == 4.5f);
    fb.valid = true; fb.speed_mps[0] = fb.speed_mps[1] = 3.0f;
    assert(vision_speed_now(&fb, &held) == 3.0f);
    puts("PASS: teammate vision to ground path to pursuit sign, lost line, bad calibration and frame");
    return 0;
}
