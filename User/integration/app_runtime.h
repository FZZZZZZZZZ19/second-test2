#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H
#include "control_api.h"
#include "vision_control.h"
#include "board_port.h"
extern AppParam g_app_param;
bool app_boot_init(void);
void app_main_poll(void);
void app_control_init(void);
void app_control_tick_isr(void);
void app_control_camera_ready(bool ok);
void app_control_publish_gyro(const GyroMeasurement *measurement);
void app_gyro_init(void);
void app_gyro_poll(const ControlSnapshot *s);
void app_gyro_zero_angle(void);
void app_exchange_publish_motion(const MotionRequest *r);
void app_exchange_read_motion(MotionRequest *r);
void app_exchange_publish_control(const ControlSnapshot *s);
void app_exchange_read_control(ControlSnapshot *s);
void app_exchange_request(uint32_t request);
uint32_t app_exchange_take_requests(void);
bool side_encoder_init(void);
bool side_encoder_sample(float dt, uint32_t now, SideFeedback *f);
void motor_init_zero(void);
void motor_apply_forward(float left, float right);
void motor_apply(float left, float right, float brake_left, float brake_right);
void motor_brake_zero(void);
bool camera_frame_init(void);
uint8_t camera_frame_init_status(void);
bool camera_frame_set_running(bool running);
void camera_frame_on_done_isr(void);
bool camera_frame_acquire(FrameView *f);
void camera_frame_release(uint32_t frame_id);
void debug_view_init(void);
void debug_view_note(const char *text);
void debug_view_uart_message(const char *text);   /* 串口发一行事件文本（如状态机变化） */
/* VOFA 正在往 UART3 写二进制包：这时候再混 ASCII 文本就会互相破坏。 */
bool debug_view_binary_stream(void);
void debug_view_poll(const ControlSnapshot *s);
void debug_view_frame(const FrameView *f, const ControlSnapshot *s, const VisionPoint preview[3],
                      VisionElementDebug element_debug);
#endif
