#ifndef PATH_GROUND_H
#define PATH_GROUND_H
#include "A_vision/vision_all.h"
/* Projects a pixel centreline (TeamLinePoint pairs, near to far, as published by team_vision_line())
 * through the ground homography and resamples it every VISION_PATH_STEP_M of arc length, starting at
 * the vehicle reference point (0, 0). Points outside the frame are skipped.
 * Fails when the calibration is missing or singular, or the path is shorter than three samples. */
bool path_ground_build(const AppParam *p, const TeamLinePoint *pts, unsigned count, VisionOutput *out);
#endif
