/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "A_vision/vision_all.h"
#include "path_ground.h"

/* The teammate's tracer still derives its own look-ahead points from this; control ignores them. */
#define TRACER_PREVIEW_PX 65

static void mark(VisionPoint *dst, const int16_t *xy, int index) {
    int u = xy[2 * index], v = xy[2 * index + 1];
    if (u >= 0 && u < (int)APP_WIDTH && v >= 0 && v < (int)APP_HEIGHT)
        *dst = (VisionPoint){(uint8_t)u, (uint8_t)v};
}

bool team_vision_step(const FrameView *frame, const AppParam *params, uint32_t session,
                      VisionOutput *out, VisionPoint preview[3]) {
    if (preview)
        for (unsigned i = 0; i < 3; i++)
            preview[i] = (VisionPoint){255, 255};
    if (!out)
        return false;
    *out = (VisionOutput){.session_id = session};
    if (!frame || !params)
        return false;
    out->frame_id = frame->frame_id;
    out->capture_ms = frame->capture_ms;
    TeamPixel points[3], near_mid;
    int element, stage;
    bool has_line = team_vision_points(frame, TRACER_PREVIEW_PX, points, &near_mid, &element, &stage);
    if (element >= 0)
        out->element_debug = (VisionElementDebug){(uint8_t)element, (uint8_t)stage, true};
    if (!has_line)
        return false;
    int count = 0;
    const int16_t *line = team_vision_path(&count);
    if (!line) { /* the tracer lost the line and kept its last one */
        out->reused_path = true;
        return false;
    }
    if (!path_ground_build(params, line, count, out))
        return false;
    if (preview) {
        mark(&preview[0], line, 0);
        mark(&preview[1], line, count / 2);
        mark(&preview[2], line, count - 1);
    }
    out->valid = true;
    return true;
}
