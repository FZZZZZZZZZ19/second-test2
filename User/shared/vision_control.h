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
static inline bool vision_element_entered(uint8_t *prev, const VisionElementDebug *d, uint8_t element) {
    if (!d->available)
        return false;
    bool entered = d->state == element && *prev != element;
    *prev = d->state;
    return entered;
}

/* Speed the steering look-ahead uses: the mean wheel speed, or the last good one while the feedback is invalid.
 * Falling back to 0 would shrink the aim point from its full distance to aim_base for that frame. */
static inline float vision_speed_now(const SideFeedback *f, float *last) {
    if (f->valid)
        *last = .5f * (f->speed_mps[0] + f->speed_mps[1]);
    return *last;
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
