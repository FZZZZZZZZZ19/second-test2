/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "app_runtime.h"
#include "../vision/A_vision/vision_all.h"
#include "pursuit.h"
#include "zf_common_headfile.h"
#include <math.h>
#include <stdio.h>
AppParam g_app_param;
static uint32_t pipeline_session;
static VisionOutput observation; /* static: the 2 KiB stack has no room for a path */
static uint8_t last_element;
static uint8_t sent_state = 0xff, sent_flag = 0xff; /* 上次回传过的状态机数值，变了才发 */
bool app_boot_init(void) {
    board_clock_init();
    /* 链路固定在 115200：模块已用 AT+BAUD8 改过，不再考虑 9600。 */
    uart_init(DEBUG_UART_INDEX, 115200, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    board_uart3_own_rx();   /* 串口命令由本程序解析 */
    board_controls_init();
    param_defaults(&g_app_param);
    (void)param_store_load(&g_app_param);
    (void)side_encoder_init();
    app_control_init();
    pit_ms_init(TIM6_PIT, APP_CONTROL_PERIOD_MS);
    /* Supplied working example initializes ST7735S before the camera. */
    debug_view_init();
    system_delay_ms(1000);
    bool ok = camera_frame_init();
    app_control_camera_ready(ok);
    (void)camera_frame_set_running(false);
    app_gyro_init();
    debug_view_uart_message("FW " APP_VERSION);   /* 终端里能看到车上固件版本 */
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
            sent_state = sent_flag = 0xff;
        }
        /* 状态机数值只在变化时回传一行 ASCII；图传开着时链路全给图片，状态一律不发。 */
        if (observation.element_debug.available && !(g_app_param.flags & APP_FLAG_IMG_TX) &&
            !debug_view_binary_stream()) {
            if (g_app_param.flags & APP_FLAG_S2_ONLY) {
                /* 只检查 Y：状态是 2 就一直回传 "S2"，不是 2 就什么都不发。回到普通模式后
                 * sent_state 置回无效，下一帧会把当前状态重新报一次。 */
                if (vision_s2_only_due(&observation.element_debug))
                    debug_view_uart_message("S2");
                sent_state = sent_flag = 0xff;
            } else {
                uint8_t st = observation.element_debug.state, fl = observation.element_debug.flag;
                /* 只发 state 时忽略 flag：flag 常常每帧来回跳，会把链路刷满 */
                bool state_only = (g_app_param.flags & APP_FLAG_STATE_ONLY) != 0;
                uint8_t cmp_flag = state_only ? 0xFF : fl;
                if (st != sent_state || cmp_flag != sent_flag) {   /* 变了才发 */
                    char msg[20];
                    if (state_only)
                        snprintf(msg, sizeof msg, "S%u", (unsigned)st);
                    else
                        snprintf(msg, sizeof msg, "S%u F%u", (unsigned)st, (unsigned)fl);
                    debug_view_uart_message(msg);
                    sent_state = st;
                    sent_flag = cmp_flag;
                }
            }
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
