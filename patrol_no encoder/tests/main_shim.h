/* Host-only screen/camera/time API for the real CPU0 main-loop regression. */
#include <stdio.h>
#define TRUE 1
#define P20_6 6
#define P20_7 7
#define P11_2 8
#define P20_9 9
#define GPI 0
#define GPIO_HIGH 1
#define GPI_PULL_UP 1
#define CCU60_CH0 0
#define TFT180_PORTAIT 0
#define TFT180_PORTAIT_180 1
#define TFT180_8X16_FONT 0
#define TFT180_6X8_FONT 1
#define RGB565_RED 1
#define RGB565_WHITE 2
#define RGB565_GREEN 3
#define RGB565_YELLOW 4
#define RGB565_BLUE 5
#define RGB565_MAGENTA 6    /* 火烧法骨架用；真实库里是 0xF81F 品红 */
#define RGB565_CYAN 7       /* 骨架跟踪出的中线用；真实库里是 0x07FF 青 */
extern volatile uint8 mt9v03x_finish_flag;
void clock_init(void);
void debug_init(void);
void system_start(void);
void system_delay_ms(uint32 ms);
void disable_Watchdog(void);
void gpio_set_level(int pin, int value);
void pit_ms_init(int channel, uint32 ms);
int mt9v03x_init(void);
void mt9v03x_set_exposure_time(uint16 value);
void tft180_set_dir(int dir);
void tft180_init(void);
void tft180_clear(void);
void tft180_set_font(int font);
void tft180_set_color(int pen, int background);
void tft180_show_string(uint16 x, uint16 y, const char *s);
void tft180_show_gray_image(uint16 x, uint16 y, const uint8 *p,
                           uint16 w, uint16 h, uint16 dw, uint16 dh, uint8 th);
void tft180_draw_point(uint16 x, uint16 y, uint16 color);
/* Deliberately no cpu_wait_event_ready: either core waiting must fail to link. */

/* UART：串口灰度图模式会切波特率、整帧发送；host 侧只记账，不真的发。 */
#define UART_0 0
#define UART0_TX_P14_0 0
#define UART0_RX_P14_1 1
#define DEBUG_UART_INDEX 0
#define DEBUG_UART_BAUDRATE 115200
#define DEBUG_UART_USE_INTERRUPT 1
void uart_init(int index, uint32 baud, int tx_pin, int rx_pin);
void uart_rx_interrupt(int index, uint8 enable);
void uart_write_buffer(int index, const void *buf, uint32 len);

void flash_read_page(uint32 sector, uint32 page, uint32 *buf, uint16 len);
void flash_write_page(uint32 sector, uint32 page, const uint32 *buf, uint16 len);
