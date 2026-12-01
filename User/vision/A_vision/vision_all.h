#ifndef TEAM_VISION_ALL_H
#define TEAM_VISION_ALL_H

#include "vision_control.h"

typedef struct { int x, y; } TeamPixel;
void team_vision_reset(void);
bool team_vision_points(const FrameView *frame, int preview_px, TeamPixel points[3],
                        TeamPixel *near_mid, int *element, int *stage);
/* Centreline of the latest freshly traced frame as x,y pixel pairs (no copy); NULL if the last
 * frame reused a cached line. The view is valid until the next team_vision_points() call. */
const int16_t *team_vision_path(int *count);
/* Adapter: one camera frame to a ground-plane path for the controller (team_vision.c). */
bool team_vision_step(const FrameView *frame, const AppParam *params, uint32_t session,
                      VisionOutput *out, VisionPoint preview[3]);
#endif
