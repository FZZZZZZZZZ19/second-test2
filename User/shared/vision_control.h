#ifndef VISION_CONTROL_H
#define VISION_CONTROL_H
#include "app_types.h"
#include <stdbool.h>
#include <stdint.h>
/* The camera origin sits this far in front of the vehicle reference point (measured wheelbase). */
#define VISION_FORWARD_OFFSET_M 0.0355f
/* The path handed to control is a ground polyline sampled at a fixed arc length. */
#define VISION_PATH_MAX 40u
#define VISION_PATH_STEP_M 0.025f

typedef struct {
    uint8_t state, flag;
    bool available;
} VisionElementDebug;

/* True only on the frame where the vision element becomes `element` (it was something else before).
 * `prev` is the caller's memory of the last element seen; a frame without element info changes nothing. */
/* "S2 only" debug mode: the link reports only while the vision state is 2 (left Y). */
static inline bool vision_s2_only_due(const VisionElementDebug *d) {
    return d->available && d->state == 2;
}

static inline bool vision_element_entered(uint8_t *prev, const VisionElementDebug *d, uint8_t element) {
    if (!d->available)
        return false;
    bool entered = d->state == element && *prev != element;
    *prev = d->state;
    return entered;
}

typedef struct {
    uint32_t frame_id, capture_ms, session_id;
    /* valid: a path traced in this frame. reused_path: the line was lost and vision kept its last
     * one (path_count is 0 then). Neither: nothing usable. */
    bool valid, reused_path;
    /* Vehicle ground coordinates in metres, x right and z forward. Sample 0 is the vehicle
     * reference point (0, 0); samples are VISION_PATH_STEP_M apart along the path. */
    uint8_t path_count;
    float path_x[VISION_PATH_MAX], path_z[VISION_PATH_MAX];
    VisionElementDebug element_debug;
} VisionOutput;
#endif
