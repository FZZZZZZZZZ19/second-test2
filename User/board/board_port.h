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
/* 启动时把 HC-06 谈成 115200：出厂模块是 9600，会先用 AT 确认再用 AT+BAUD8 改掉。
 * 返回 true 表示链路最终是 115200；false 表示模块没应答，仍停在 9600。 */
bool board_uart3_autobaud(bool force_9600);
bool board_uart3_fast(void);
bool board_uart3_tx_ready(void);
/* UART3 收到的字节总数：用来确认模块 TX 是否真的接到 PB11。 */
void board_uart3_rx_poll(void);
uint32_t board_uart3_rx_bytes(void);
uint32_t board_uart3_last_rx(void);   /* 最近 4 个字节，高字节在前 */
void board_uart3_put(uint8_t byte);
#endif
