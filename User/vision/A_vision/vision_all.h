#ifndef TEAM_VISION_ALL_H
#define TEAM_VISION_ALL_H

#include "vision_control.h"

typedef struct { int x, y; } TeamPixel;

/* 环岛 3/4 状态最短保持时间（ms）：进入 3/4 后要至少这么久才允许退出，
 * 全局变量，可以随时调整；进入后不到 200 ms 就退出视为误识别、直接放行。 */
extern int roundabout_hold_ms;
/* 主找线搜索中心列（像素）：team_vision_step() 每帧从参数 vision_center_px 写入。 */
extern int MCenter;
/* 进 Y 后方向翻转的最小间隔（毫秒）：team_vision_step() 从参数 y_flip_gap_s 写入。 */
extern uint32_t y_flip_gap_ms;
/* final_line 平滑 / Opheim 简化参数：team_vision_step() 每帧从 Flash 参数写入。 */
extern int final_smooth_win;
extern float opheim_tol;
extern float opheim_max_len;

/* 视觉 -> 电控：每帧返回 final_line 的前 TEAM_VISION_LINE_POINTS 个点，
 * 点数不足时返回实际个数（最多 100 个），不补无效点。 */
#define TEAM_VISION_LINE_POINTS 200 /* 100 covered ~0.3 m; 200 reaches the top of the image (~0.48 m) */

typedef struct {
    uint8_t x, y;   /* 原图像素坐标，x∈[0,187]、y∈[0,119] */
} TeamLinePoint;

typedef struct {
    uint32_t frame_id, capture_ms;   /* 这些点所属的帧 */
    uint8_t count;                   /* 1..100；0 表示没有可用点 */
    uint8_t element;                 /* restate：0 正常 1 十字 2 左Y 3 环岛入 4 环岛出 5 Y合并 6 直角 */
    bool fresh;                      /* true=本帧重新寻到线；false=沿用上一帧 */
    TeamLinePoint point[TEAM_VISION_LINE_POINTS];
} TeamVisionLine;

void team_vision_reset(void);
bool team_vision_points(const FrameView *frame, int preview_px, TeamPixel points[3],
                        TeamPixel *near_mid, int *element, int *stage);
/* 电控读取入口：final_line 的前 100 个点（不够就返回实际个数）。 */
const TeamVisionLine *team_vision_line(void);
/* V2.0 纯跟踪链路：最近一帧新寻到的中线，x,y 像素对，从近到远；
 * 本帧沿用旧线时返回 NULL（此时中线属于更早的帧）。视图在下一次
 * team_vision_points() 前有效。 */
const int16_t *team_vision_path(int *count);
/* Adapter: one camera frame to a ground-plane path for the controller (team_vision.c). */
bool team_vision_step(const FrameView *frame, const AppParam *params, uint32_t session,
                      VisionOutput *out, VisionPoint preview[3]);
#endif
