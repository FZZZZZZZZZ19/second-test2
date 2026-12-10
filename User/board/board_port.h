#ifndef BOARD_PORT_H
#define BOARD_PORT_H
#include "app_types.h"
typedef uint32_t BoardIrqToken;
BoardIrqToken board_irq_save(void);
void board_irq_restore(BoardIrqToken token);
void board_memory_barrier(void);
void board_clock_init(void);
void board_clock_tick(void);
uint32_t board_time_ms(void);
uint32_t board_time_us(void);
bool board_motor_init_zero(void);
void board_motor_write_en(SideId side, uint32_t duty);
void board_motor_write_ph(SideId side, bool level);
/* reverse = false drives the wheel forward (the PH level that was measured on the car). */
void board_motor_set_reverse(SideId side, bool reverse);
void board_encoder_init(void);
uint16_t board_encoder_raw16(SideId side);
bool board_camera_stop(void);
bool board_camera_start(void);
bool board_imu_init(void);
int board_imu_read(bool calibration, float *z, float *norm, float *accel);
void board_controls_init(void);
uint8_t board_key_code(void);
/* UART3 (VOFA / HC-06) byte access that never waits: put only after tx_ready() is true. */
bool board_uart3_tx_ready(void);
/* 取走 UART3 收到的字节（本程序不使用接收数据，只防止缓冲溢出）。 */
void board_uart3_own_rx(void);   /* 关闭逐飞的 RX 中断，收到的字节交给 board_uart3_rx_poll */
void board_uart3_rx_poll(void);
/* 最近一条命令（F/B/L/R/S/P）与它的年龄；没收到过命令时返回 0。 */
char board_uart3_last_command(uint32_t *age_ms);
/* 取走一条重传请求（App 说“缺第 idx 块”）；有请求返回 true。 */
bool board_uart3_take_retry(uint16_t *seq, uint8_t *index);
/* 用 AT 指令把 HC-06 从 9600 切到 115200；成功返回 true，reply 带回模块的原始应答（给屏幕显示）。 */
bool board_uart3_to_115200(char *reply, unsigned size);
void board_uart3_put(uint8_t byte);
#endif
