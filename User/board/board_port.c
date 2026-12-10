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
/* 接收上位机遥控命令：一行一个字符（F/B/L/R/S/P）， 或 
 结尾。 */
#define CMD_LINE_MAX 8u
static char cmd_line[CMD_LINE_MAX];
static uint8_t cmd_len;
static volatile char last_cmd;
static volatile uint32_t last_cmd_ms;

/* 读串口直到超时，把收到的字符存进 out；返回是否收到任何内容。 */
static bool uart3_listen(uint32_t ms, char *out, unsigned max) {
    unsigned n = 0;
    uint32_t start = board_time_us();
    out[0] = 0;
    /* 不睡眠：9600 下每毫秒 1 字节还行，115200 下每毫秒约 11 字节，
     * 睡 1 ms 只留得住最后一个字节，"OK" 会被冲掉。 */
    while ((uint32_t)(board_time_us() - start) < ms * 1000u) {
        while (USART3->STATR & USART_FLAG_RXNE) {
            char c = (char)(USART3->DATAR & 0xff);
            if (n < max - 1) { out[n++] = c; out[n] = 0; }
        }
    }
    return n > 0;
}

bool board_uart3_to_115200(char *reply, unsigned size) {
    /* 先按 9600 找模块：应答就把模块切到 115200 */
    uart_init(UART_3, 9600, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(UART_3, 0);
    uart_write_buffer(UART_3, (const uint8_t *)"AT\r\n", 4);
    if (uart3_listen(200, reply, size) && strstr(reply, "OK")) {
        uart_write_buffer(UART_3, (const uint8_t *)"AT+BAUD8\r\n", 11);
        (void)uart3_listen(400, reply, size);
    }
    /* 不管是刚切的还是本来就 115200，在 115200 上握手确认 */
    uart_init(UART_3, 115200, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(UART_3, 0);
    uart_write_buffer(UART_3, (const uint8_t *)"AT\r\n", 4);
    if (uart3_listen(300, reply, size) && strstr(reply, "OK"))
        return true;
    /* 失败也要回到开机默认的 115200，否则这条链路会一直停在 9600 直到重启 */
    uart_init(UART_3, 115200, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    return false;
}

void board_uart3_own_rx(void) {
    uart_rx_interrupt(UART_3, 0);   /* zf 的调试 FIFO 不再抢数据 */
}

static volatile uint16_t retry_seq;
static volatile uint8_t retry_index;
static volatile bool retry_pending;

static int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* 一帧命令：'$' + 命令字符 + 两位十六进制校验(命令^0x5A) + 换行；也接受单个裸命令字符。 */
void board_uart3_rx_poll(void) {
    while (USART3->STATR & USART_FLAG_RXNE) {
        char c = (char)(USART3->DATAR & 0xff);
        if (c == '\r' || c == '\n') {
            if (cmd_len) {
                char ok = 0;
                if (cmd_line[0] == '$' && cmd_len >= 4) {
                    int hi = hex_digit(cmd_line[2]), lo = hex_digit(cmd_line[3]);
                    if (hi >= 0 && lo >= 0 && ((hi << 4) | lo) == ((uint8_t)cmd_line[1] ^ 0x5A))
                        ok = cmd_line[1];
                } else if (cmd_line[0] == 'R' && cmd_len >= 7) {
                    /* R + 4 位十六进制 seq + 2 位十六进制块号：App 要求重发这一块 */
                    uint16_t s = 0;
                    int bad = 0;
                    for (unsigned i = 1; i <= 4; i++) {
                        int d = hex_digit(cmd_line[i]);
                        if (d < 0) { bad = 1; break; }
                        s = (uint16_t)((s << 4) | (uint16_t)d);
                    }
                    int hi = hex_digit(cmd_line[5]), lo = hex_digit(cmd_line[6]);
                    if (!bad && hi >= 0 && lo >= 0) {
                        retry_seq = s;
                        retry_index = (uint8_t)((hi << 4) | lo);
                        retry_pending = true;
                    }
                } else if (cmd_len == 1) {
                    ok = cmd_line[0];
                }
                if (ok) {
                    last_cmd = ok;
                    last_cmd_ms = board_time_ms();
                }
                cmd_len = 0;
            }
        } else if (cmd_len < CMD_LINE_MAX - 1) {
            cmd_line[cmd_len++] = c;
        }
    }
}

bool board_uart3_take_retry(uint16_t *seq, uint8_t *index) {
    if (!retry_pending)
        return false;
    BoardIrqToken t = board_irq_save();
    retry_pending = false;
    if (seq) *seq = retry_seq;
    if (index) *index = retry_index;
    board_irq_restore(t);
    return true;
}

char board_uart3_last_command(uint32_t *age_ms) {
    char c = last_cmd;
    if (age_ms)
        *age_ms = c ? board_time_ms() - last_cmd_ms : UINT32_MAX;
    return c;
}


bool board_uart3_tx_ready(void) {
    return (USART3->STATR & USART_FLAG_TXE) != 0;
}
void board_uart3_put(uint8_t byte) {
    USART3->DATAR = byte;
}
