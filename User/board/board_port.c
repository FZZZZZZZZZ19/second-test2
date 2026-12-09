/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "board_port.h"
#include "board_config.h"
#include "zf_common_headfile.h"
#if !BOARD_PINMAP_CONFIRMED
#error Verify board pin assignment before building target firmware
#endif
static volatile uint64_t time_base;
static volatile uint16_t time_last;
BoardIrqToken board_irq_save(void) {
    uint32_t token;
    __asm volatile("csrr %0, 0x800" : "=r"(token)::"memory");
    __disable_irq();
    return token & 0x88u;
}
void board_irq_restore(BoardIrqToken token) {
    uint32_t mask = 0x88u;
    __asm volatile("csrc 0x800, %0" ::"r"(mask) : "memory");
    __asm volatile("csrs 0x800, %0" ::"r"(token) : "memory");
}
void board_memory_barrier(void) {
    __asm volatile("fence rw,rw" ::: "memory");
}
void board_clock_init(void) {
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    uint32_t hz = clocks.PCLK1_Frequency;
    if ((RCC->CFGR0 & RCC_PPRE1) >= RCC_PPRE1_DIV2)
        hz *= 2;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    TIM_TimeBaseInitTypeDef t = {0};
    t.TIM_Period = 65535;
    t.TIM_Prescaler = (uint16_t)(hz / 1000000u - 1u);
    t.TIM_CounterMode = TIM_CounterMode_Up;
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM7, &t);
    TIM_SetCounter(TIM7, 0);
    TIM_Cmd(TIM7, ENABLE);
    time_last = 0;
    time_base = 0;
}
void board_clock_tick(void) {
    BoardIrqToken t = board_irq_save();
    uint16_t raw = (uint16_t)TIM7->CNT;
    time_base += (uint16_t)(raw - time_last);
    time_last = raw;
    board_irq_restore(t);
}
static uint64_t clock_us(void) {
    BoardIrqToken t = board_irq_save();
    uint64_t value = time_base + (uint16_t)((uint16_t)TIM7->CNT - time_last);
    board_irq_restore(t);
    return value;
}
uint32_t board_time_ms(void) {
    return (uint32_t)(clock_us() / 1000u);
}
uint32_t board_time_us(void) {
    return (uint32_t)clock_us();
}
void board_encoder_init(void) {
    encoder_quad_init(BOARD_LEFT_ENCODER, TIM2_ENCOEDER_MAP0_CH1_A0, TIM2_ENCOEDER_MAP0_CH2_A1);
    encoder_quad_init(BOARD_RIGHT_ENCODER, TIM4_ENCOEDER_MAP1_CH1_D12, TIM4_ENCOEDER_MAP1_CH2_D13);
}
uint16_t board_encoder_raw16(SideId s) {
    return (uint16_t)encoder_get_count(s == SIDE_LEFT ? BOARD_LEFT_ENCODER : BOARD_RIGHT_ENCODER);
}
bool board_camera_stop(void) {
    DVP->CR0 &= (uint8_t)~RB_DVP_ENABLE;
    DVP->CR1 &= (uint8_t)~RB_DVP_DMA_EN;
    board_memory_barrier();
    return !(DVP->CR0 & RB_DVP_ENABLE);
}
bool board_camera_start(void) {
    /* Same native initialization as the working example. No per-frame reset. */
    DVP->IFR = 0;
    dvp_camera_init((uint32 *)&mt9v03x_image[0][0], (uint32 *)&mt9v03x_image[0][0],
                    MT9V03X_W * MT9V03X_H, MT9V03X_H);
    board_memory_barrier();
    return (DVP->CR0 & RB_DVP_ENABLE) && (DVP->CR1 & RB_DVP_DMA_EN);
}
void board_controls_init(void) {
    gpio_init(B14, GPI, 1, GPI_PULL_UP);
    gpio_init(B12, GPI, 1, GPI_PULL_UP);
    gpio_init(D8, GPI, 1, GPI_PULL_UP);
}
uint8_t board_key_code(void) {
    return (uint8_t)((gpio_get_level(B14) << 2) | (gpio_get_level(B12) << 1) | gpio_get_level(D8));
}
static bool uart3_fast;   /* the link ended up at 115200 */
static volatile uint32_t uart3_rx_bytes;
static volatile uint32_t uart3_last_rx;

/* 轮询取走 RX 并计数。zf 的 RX 中断在协商结束后保持关闭，收到的数据本程序不使用。 */
void board_uart3_rx_poll(void) {
    while (USART3->STATR & USART_FLAG_RXNE) {
        uart3_last_rx = (uart3_last_rx << 8) | ((uint32_t)USART3->DATAR & 0xffu);
        uart3_rx_bytes++;
    }
}
uint32_t board_uart3_rx_bytes(void) {
    return uart3_rx_bytes;
}
uint32_t board_uart3_last_rx(void) {
    return uart3_last_rx;
}

/* 轮询读取，直到收到 "OK" 或超时。RX 中断在协商期间关闭，避免应答被中断搬走。 */
static bool uart3_wait_ok(uint32_t timeout_ms) {
    char got[16];
    unsigned n = 0;
    got[0] = 0;
    for (uint32_t ms = 0; ms < timeout_ms; ms++) {
        while (USART3->STATR & USART_FLAG_RXNE) {   /* 把已到达的字节一次取完 */
            char c = (char)(USART3->DATAR & 0xff);
            if (n < sizeof got - 1) got[n++] = c;
            got[n] = 0;
            for (unsigned i = 1; i < n; i++)
                if (got[i - 1] == 'O' && got[i] == 'K')
                    return true;
        }
        system_delay_ms(1);                        /* 每 1 ms 检查一次，最多等 timeout_ms */
    }
    return false;
}

static void uart3_flush_rx(void) {
    while (USART3->STATR & USART_FLAG_RXNE)
        (void)USART3->DATAR;
}

/* 在指定波特率下发一条命令并等应答。 */
static bool uart3_ask(uint32_t baud, const char *cmd, unsigned len, uint32_t timeout_ms) {
    uart_init(UART_3, baud, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(UART_3, 0);
    uart3_flush_rx();
    uart_write_buffer(UART_3, (const uint8_t *)cmd, len);
    return uart3_wait_ok(timeout_ms);
}

bool board_uart3_autobaud(bool force_9600) {
    if (force_9600) {                 /* 菜单里强制 9600：不做任何 AT 交互 */
        uart_init(UART_3, 9600, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
        uart_rx_interrupt(UART_3, 0);
        uart3_fast = false;
        return false;
    }
    /* 出厂 HC-06 是 9600：先招呼它，能应答就把它永久改到 115200，再按 115200 重开串口并复核。 */
    for (unsigned tries = 0; tries < 2; tries++) {
        if (!uart3_ask(9600, "\r\nAT\r\n", 6, 150))
            continue;
        (void)uart3_ask(9600, "AT+BAUD8\r\n", 11, 300);
        if (uart3_ask(115200, "AT\r\n", 4, 150)) {
            uart3_fast = true;
            uart_rx_interrupt(UART_3, 0);
            return true;
        }
        break;                       /* 改口失败：按 9600 继续，功能可用但慢 */
    }
    if (uart3_ask(115200, "AT\r\n", 4, 150)) {
        uart3_fast = true;
        uart_rx_interrupt(UART_3, 0);
        return true;
    }
    uart_init(UART_3, 9600, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(UART_3, 0);      /* 由 board_uart3_rx_poll() 轮询计数 */
    uart3_fast = false;
    return false;
}

bool board_uart3_fast(void) {
    return uart3_fast;
}

bool board_uart3_tx_ready(void) {
    return (USART3->STATR & USART_FLAG_TXE) != 0;
}
void board_uart3_put(uint8_t byte) {
    USART3->DATAR = byte;
}
