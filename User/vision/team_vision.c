/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "A_vision/vision_all.h"
#include "path_ground.h"

/* The teammate's tracer still derives its own look-ahead points from this; control ignores them. */
#define TRACER_PREVIEW_PX 65

/* 上一个 session 的编号：每次发车（session 变化）重新标定车体中心横向零点。 */
static uint32_t s_session;
static bool s_session_valid;

/* Preview marks: the start, middle and end of the centreline control is following. */
static void mark(VisionPoint *dst, const TeamLinePoint *pts, unsigned index) {
    *dst = (VisionPoint){pts[index].x, pts[index].y};
}

bool team_vision_step(const FrameView *frame, const AppParam *params, uint32_t session,
                      VisionOutput *out, VisionPoint preview[3]) {
    if (preview)
        for (unsigned i = 0; i < 3; i++)
            preview[i] = (VisionPoint){255, 255};
    if (!out)
        return false;
    *out = (VisionOutput){.session_id = session};
    /* 新 session：第一次识别时重新用第一个线点标定车体中心的横向零点。 */
    if (!s_session_valid || session != s_session) {
        path_ground_reset_center();
        s_session = session;
        s_session_valid = true;
    }
    if (!frame || !params)
        return false;
    /* 菜单里可调的视觉参数：主找线中心列、环岛 3/4 最短保持时间。 */
    MCenter = (int)(params->vision_center_px + .5f);
    if (MCenter < 0)
        MCenter = 0;
    else if (MCenter >= (int)APP_WIDTH)
        MCenter = APP_WIDTH - 1;
    roundabout_hold_ms = (int)(params->roundabout_hold_ms + .5f);
    if (roundabout_hold_ms < 0)
        roundabout_hold_ms = 0;
    y_flip_gap_ms = (params->y_flip_gap_s > 0)
        ? (uint32_t)(params->y_flip_gap_s * 1000.0f + .5f) : 0u;
    /* final_line 平滑 / Opheim 简化参数 */
    final_smooth_win = (int)(params->final_smooth_win + .5f);
    if (final_smooth_win < 0)
        final_smooth_win = 0;
    opheim_tol = params->opheim_tol;
    if (opheim_tol < 0)
        opheim_tol = 0;
    opheim_max_len = params->opheim_max_len;
    if (opheim_max_len < 0)
        opheim_max_len = 0;
    out->frame_id = frame->frame_id;
    out->capture_ms = frame->capture_ms;
    TeamPixel points[3], near_mid;
    int element, stage;
    bool has_line = team_vision_points(frame, TRACER_PREVIEW_PX, points, &near_mid, &element, &stage);
    if (element >= 0)
        out->element_debug = (VisionElementDebug){(uint8_t)element, (uint8_t)stage, true};
    if (!has_line)
        return false;
    /* The published line is only this frame's when `fresh`; otherwise the tracer kept an older one. */
    const TeamVisionLine *line = team_vision_line();
    if (!line->fresh) {
        out->reused_path = true;
        return false;
    }
    if (line->count < 3 || !path_ground_build(params, line->point, line->count, out))
        return false;
    if (preview) {
        mark(&preview[0], line->point, 0);
        mark(&preview[1], line->point, line->count / 2);
        mark(&preview[2], line->point, line->count - 1);
    }
    out->valid = true;
    return true;
}
