/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "path_ground.h"
#include <math.h>
#include <string.h>

/* A gap this large between neighbouring pixels means the contour jumped to another line. */
#define MAX_GAP_M 0.15f
#define MAX_FIRST_GAP_M 0.50f
#define MIN_SAMPLES 3u

/* 车体中心的横向零点：第一次识别赛道时，用点集第一个点的映射 x 标定一次，
 * 之后所有路径的 x 都减去它。这样"车正好在道路中心"时路径近点 x=0，
 * 横向偏差仍然保留（可以回中）。每个 session 由 team_vision.c 复位重标。 */
static bool s_center_valid;
static float s_center_x;

void path_ground_reset_center(void)
{
    s_center_valid = false;
    s_center_x = 0;
}


static bool project(const AppParam *p, float u, float v, float *x, float *z) {
    float w = p->ground_h6 * u + p->ground_h7 * v + 1;
    if (!isfinite(w) || fabsf(w) < 1e-6f)
        return false;
    *x = (p->ground_h0 * u + p->ground_h1 * v + p->ground_h2) / w;
    *z = (p->ground_h3 * u + p->ground_h4 * v + p->ground_h5) / w - VISION_FORWARD_OFFSET_M;
    return isfinite(*x) && isfinite(*z);
}

bool path_ground_build(const AppParam *p, const TeamLinePoint *pts, unsigned count, VisionOutput *out) {
    if (!p || !pts || !out || count < 2)
        return false;
    float h[] = {p->ground_h0, p->ground_h1, p->ground_h2, p->ground_h3,
                 p->ground_h4, p->ground_h5, p->ground_h6, p->ground_h7};
    for (unsigned i = 0; i < 8; i++)
        if (!isfinite(h[i]))
            return false;
    float det = h[0] * (h[4] - h[5] * h[7]) - h[1] * (h[3] - h[5] * h[6]) +
                h[2] * (h[3] * h[7] - h[4] * h[6]);
    if (!isfinite(det) || fabsf(det) < 1e-12f)
        return false;
    out->path_x[0] = 0;
    out->path_z[0] = 0;
    unsigned n = 1;
    float prev_x = 0, prev_z = 0, remaining = VISION_PATH_STEP_M;
    bool first = true;
    for (unsigned i = 0; i < count && n < VISION_PATH_MAX; i++) {
        float qx, qz;
        /* Published points are uint8 and already inside the image, but keep the bounds check: the
         * projection must never see a pixel the calibration was not made for. */
        unsigned u = pts[i].x, v = pts[i].y;
        if (u >= APP_WIDTH || v >= APP_HEIGHT || !project(p, (float)u, (float)v, &qx, &qz))
            continue;
        if (first) {
            /* 第一个有效线点的映射 x 就是车体中心的横向零点。只取靠底部的点：
             * 起步时底部若被挡住、从很高的行开始找线，先不标定（按原坐标建路径），
             * 等下面露出来再标，避免零点被远处透视带偏。 */
            if (!s_center_valid && v + 10u >= (unsigned)APP_HEIGHT) {
                s_center_x = qx;
                s_center_valid = true;
            }
            first = false;
        }
        /* 先减掉中心偏移再算步长：否则 x 偏移会被算进每一段的长度，重采样步长就不是 2.5 cm 了。 */
        qx -= s_center_x;
        float seg = hypotf(qx - prev_x, qz - prev_z);
        if (seg < 1e-4f)
            continue;
        if (seg > (n == 1 ? MAX_FIRST_GAP_M : MAX_GAP_M))
            break;
        while (seg >= remaining && n < VISION_PATH_MAX) {
            float t = remaining / seg;
            prev_x += (qx - prev_x) * t;
            prev_z += (qz - prev_z) * t;
            out->path_x[n] = prev_x;
            out->path_z[n] = prev_z;
            n++;
            seg = hypotf(qx - prev_x, qz - prev_z);
            remaining = VISION_PATH_STEP_M;
        }
        remaining -= seg;
        prev_x = qx;
        prev_z = qz;
    }
    if (n < MIN_SAMPLES)
        return false;
    out->path_count = (uint8_t)n;
    return true;
}
