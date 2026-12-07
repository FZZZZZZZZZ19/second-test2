#include "path_ground.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static AppParam params(void) {
    AppParam p;
    param_defaults(&p);
    /* x = .001 (u - 94), z = .65 - .005 v - camera offset: a plain top-down scale. */
    p.ground_h0 = .001f; p.ground_h1 = 0; p.ground_h2 = -.094f;
    p.ground_h3 = 0; p.ground_h4 = -.005f; p.ground_h5 = .65f;
    p.ground_h6 = 0; p.ground_h7 = 0;
    return p;
}

int main(void) {
    AppParam p = params();
    TeamLinePoint xy[120];
    VisionOutput out;

    /* A vertical stripe at u=94 from the bottom row to the top. */
    for (unsigned i = 0; i < 120; i++) { xy[i].x = 94; xy[i].y = (uint8_t)(119 - i); }
    memset(&out, 0, sizeof out);
    assert(path_ground_build(&p, xy, 120, &out));
    float far_z = .65f - VISION_FORWARD_OFFSET_M;            /* v = 0 */
    unsigned expected = 1 + (unsigned)(far_z / VISION_PATH_STEP_M);
    assert(out.path_count == expected && expected <= VISION_PATH_MAX);
    assert(out.path_x[0] == 0 && out.path_z[0] == 0);
    for (unsigned i = 1; i < out.path_count; i++) {
        assert(fabsf(out.path_x[i]) < 1e-5f);
        assert(fabsf(out.path_z[i] - out.path_z[i - 1] - VISION_PATH_STEP_M) < 1e-4f); /* even arc spacing */
    }

    /* Vehicle-centre lateral zero: the first recognised point's mapped x becomes
     * x = 0 for this session; later frames keep their offset relative to it. */
    for (unsigned i = 0; i < 120; i++) { xy[i].x = 104; xy[i].y = (uint8_t)(119 - i); }
    path_ground_reset_center();
    assert(path_ground_build(&p, xy, 120, &out));
    for (unsigned i = 1; i < out.path_count; i++) assert(fabsf(out.path_x[i]) < 1e-5f); /* u=104 became 0 */
    for (unsigned i = 0; i < 120; i++) xy[i].x = 94;
    assert(path_ground_build(&p, xy, 120, &out));
    assert(out.path_x[out.path_count - 1] < -0.005f); /* same session: the offset is kept */
    path_ground_reset_center();
    assert(path_ground_build(&p, xy, 120, &out));
    for (unsigned i = 1; i < out.path_count; i++) assert(fabsf(out.path_x[i]) < 1e-5f); /* re-captured */

    /* A stripe right of the car lands at positive x (right positive). */
    for (unsigned i = 0; i < 120; i++) xy[i].x = 134;
    assert(path_ground_build(&p, xy, 120, &out));
    assert(out.path_x[out.path_count - 1] > .03f);
    for (unsigned i = 0; i < 120; i++) xy[i].x = 54;
    assert(path_ground_build(&p, xy, 120, &out));
    assert(out.path_x[out.path_count - 1] < -.03f);

    /* A jump to another contour ends the path at the jump (here after 60 rows = 0.3 m). */
    for (unsigned i = 0; i < 120; i++) { xy[i].x = 94; xy[i].y = (uint8_t)(119 - i); }
    for (unsigned i = 61; i < 120; i++) xy[i].y = 0;
    xy[60].y = 0; /* the 61st point is 60 rows (0.3 m) away from the 60th */
    assert(path_ground_build(&p, xy, 120, &out));
    float last_z = out.path_z[out.path_count - 1];
    assert(last_z > .25f && last_z < .32f);

    /* Points outside the frame are skipped, not clamped (uint8 can still exceed the 188 px width). */
    for (unsigned i = 0; i < 120; i++) { xy[i].x = 94; xy[i].y = (uint8_t)(119 - i); }
    xy[0].x = 200; xy[2].x = 255;
    assert(path_ground_build(&p, xy, 120, &out) && out.path_count >= 20);

    /* Failures: too short, bad calibration, bad input. */
    for (unsigned i = 0; i < 4; i++) { xy[i].x = 94; xy[i].y = (uint8_t)(119 - i); }
    assert(!path_ground_build(&p, xy, 4, &out));
    AppParam bad = params();
    memset(&bad.ground_h0, 0, 8 * sizeof(float));
    assert(!path_ground_build(&bad, xy, 4, &out)); /* singular */
    bad = params(); bad.ground_h4 = NAN;
    assert(!path_ground_build(&bad, xy, 4, &out));
    assert(!path_ground_build(&p, NULL, 4, &out) && !path_ground_build(&p, xy, 1, &out) &&
           !path_ground_build(NULL, xy, 4, &out) && !path_ground_build(&p, xy, 4, NULL));
    puts("PASS: homography projection, 2.5 cm arc resampling, side sign, jump cut, bounds and bad calibration");
    return 0;
}
