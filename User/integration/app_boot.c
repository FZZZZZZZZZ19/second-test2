/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "app_runtime.h"
#include "../vision/A_vision/vision_all.h"
#include "pursuit.h"
#include "zf_common_headfile.h"
#include <math.h>
AppParam g_app_param;
static uint32_t pipeline_session;
static VisionOutput observation; /* static: the 2 KiB stack has no room for a path */
static uint8_t last_element;     /* vision element of the previous frame, for the roundabout-exit kick */
bool app_boot_init(void) {
    board_clock_init();
    board_controls_init();
    param_defaults(&g_app_param);
    (void)param_store_load(&g_app_param);
    (void)side_encoder_init();
    app_control_init();
    pit_ms_init(TIM6_PIT, APP_CONTROL_PERIOD_MS);
    /* Supplied working example initializes ST7735S before the camera. */
    debug_view_init();
    system_delay_ms(1000);
    /* 屏幕已初始化后再谈串口波特率：HC-06 出厂 9600 -> 115200，失败则停在 9600。 */
    bool force_9600 = (g_app_param.flags & APP_FLAG_UART3_9600) != 0;
    debug_view_note(board_uart3_autobaud(force_9600)
                        ? "HC-06: 115200"
                        : force_9600 ? "HC-06: 9600 (forced)" : "HC-06: 9600 AT FAIL");
    bool ok = camera_frame_init();
    app_control_camera_ready(ok);
    (void)camera_frame_set_running(false);
    app_gyro_init();
    return ok;
}
void app_main_poll(void) {
    ControlSnapshot snapshot;
    app_exchange_read_control(&snapshot);
    app_gyro_poll(&snapshot);
    if (pipeline_session != snapshot.session_id) {
        pipeline_session = snapshot.session_id;
        team_vision_reset();
        last_element = 0;
    }
    board_uart3_rx_poll();
    FrameView frame;
    if (camera_frame_acquire(&frame)) {
        VisionPoint preview[3];
        (void)team_vision_step(&frame, &g_app_param, snapshot.session_id, &observation, preview);
        /* The kick only matters while running; elsewhere the edge memory just follows the (reset) vision. */
        bool exit_kick = vision_element_entered(&last_element, &observation.element_debug, APP_EXIT_KICK_ELEMENT) &&
                         snapshot.mode == RUN_TUNE_RUNNING;
        if (snapshot.mode != RUN_TUNE_RUNNING) {
            team_vision_reset();
            last_element = 0;
        }
        MotionRequest request = {.frame_id = frame.frame_id, .capture_ms = frame.capture_ms,
                                 .session_id = snapshot.session_id, .reused_path = observation.reused_path,
                                 .exit_kick = exit_kick,
                                 .element_known = observation.element_debug.available,
                                 .element_state = observation.element_debug.state};
        PursuitOutput pursuit;
        float speed_now = snapshot.feedback.valid
            ? .5f * (snapshot.feedback.speed_mps[0] + snapshot.feedback.speed_mps[1]) : 0;
        if (observation.valid && pursuit_step(&observation, &g_app_param, speed_now, &pursuit)) {
            request.valid = true;
            request.curvature_cmd = pursuit.curvature;
            request.speed_target_mps = pursuit.speed_mps;
            request.aim_dist_m = hypotf(pursuit.aim_x, pursuit.aim_z);
        }
        app_exchange_publish_motion(&request);
        debug_view_frame(&frame, &snapshot, preview, observation.element_debug);
        camera_frame_release(frame.frame_id);
    }
    debug_view_poll(&snapshot);
}
