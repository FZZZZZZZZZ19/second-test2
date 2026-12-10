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
static uint32_t sent_state_ms;                      /* 上次发送时间，用于限流 */
bool app_boot_init(void) {
    board_clock_init();
    /* 参数还不知道时先按出厂模块的 9600 起，读完 Flash 再按标志改。 */
    uart_init(DEBUG_UART_INDEX, 9600, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    board_uart3_own_rx();   /* 串口命令由本程序解析 */
    board_controls_init();
    param_defaults(&g_app_param);
    (void)param_store_load(&g_app_param);
    /* 必须在 param_store_load 之后：之前读到的还是全 0 的 g_app_param，
     * 会让每次开机都按 115200 启动，而模块是 9600 时整条链路都是乱码。 */
    if (!(g_app_param.flags & APP_FLAG_UART3_9600))
        uart_init(DEBUG_UART_INDEX, 115200, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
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
        /* 状态机数值只在变化时回传一行 ASCII，省带宽也不再刷屏。 */
        if (observation.element_debug.available) {
            uint8_t st = observation.element_debug.state, fl = observation.element_debug.flag;
            if ((st != sent_state || fl != sent_flag) &&
                (uint32_t)(board_time_ms() - sent_state_ms) >= APP_STATE_MSG_MIN_MS) {
                char msg[20];
                snprintf(msg, sizeof msg, "S%u F%u", (unsigned)st, (unsigned)fl);
                debug_view_uart_message(msg);
                sent_state = st;
                sent_flag = fl;
                sent_state_ms = board_time_ms();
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
