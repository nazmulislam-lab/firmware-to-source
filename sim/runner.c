/* Runs one or more Uno firmwares in simavr against a scripted set of inputs and prints everything the chip does
 * on its pins, PWM outputs and serial port.
 *   runner FW.hex SCENARIO DURATION_US [COVERAGE_OUT]
 * Scenario lines:  <time_us> P <arduino pin> <0|1>  |  <time_us> A <channel> <millivolts>  |  <time_us> S <byte>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_hex.h>
#include <simavr/avr_ioport.h>
#include <simavr/avr_adc.h>
#include <simavr/avr_uart.h>
#include <simavr/avr_eeprom.h>
#include <simavr/avr_spi.h>
#include <simavr/avr_twi.h>

typedef struct { uint64_t t; char k; int a, b; } ev_t;
static ev_t ev[20000];
static int nev;
static avr_t *avr;
static int uart_xon = 1;
static uint8_t rxq[4096];
static unsigned rxh, rxt;

#define US(c) ((unsigned long long)((c) / 16))
static void on_uart(struct avr_irq_t *i, uint32_t v, void *p) { printf("%llu U %u\n", US(avr->cycle), v & 0xff); }
static void on_spi(struct avr_irq_t *i, uint32_t v, void *p) { printf("%llu I %u\n", US(avr->cycle), v & 0xff); }
static void on_twi(struct avr_irq_t *i, uint32_t v, void *p) { printf("%llu W %u\n", US(avr->cycle), v); }
static void on_xon(struct avr_irq_t *i, uint32_t v, void *p) { uart_xon = 1; }
static void on_xoff(struct avr_irq_t *i, uint32_t v, void *p) { uart_xon = 0; }
static void quiet(avr_t *a, const int l, const char *f, va_list v) {}

static const uint8_t watch[] = {0x24, 0x25, 0x27, 0x28, 0x2A, 0x2B, 0x44, 0x47, 0x48, 0x80, 0x88, 0x89, 0x8A, 0x8B, 0xB0, 0xB3, 0xB4};

int main(int argc, char **argv) {
    if (argc < 4) return 2;
    avr_global_logger_set(quiet);
    uint32_t size = 0, start = 0;
    uint8_t *hex = read_ihex_file(argv[1], &size, &start);
    if (!hex) return 3;
    avr = avr_make_mcu_by_name("atmega328p");
    avr_init(avr);
    avr->frequency = 16000000;
    avr->vcc = avr->avcc = avr->aref = 5000;
    avr->sleep = avr_callback_sleep_raw;
    avr->run = avr_callback_run_raw;
    avr->log = 0;
    avr_loadcode(avr, hex, size, start);
    avr->codeend = avr->flashend;
    avr->pc = start;
    /* fixed junk in RAM, as after a real power-up, so that code reading uninitialised memory shows */
    for (int i = 0x100; i <= avr->ramend; i++) avr->data[i] = 0xA5;
    uint32_t fl = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &fl);
    fl &= ~(AVR_UART_FLAG_STDIO | AVR_UART_FLAG_POLL_SLEEP);
    avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &fl);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), on_uart, 0);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUT_XON), on_xon, 0);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUT_XOFF), on_xoff, 0);
    avr_irq_t *q = avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_OUTPUT);
    if (q) avr_irq_register_notify(q, on_spi, 0);
    q = avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT);
    if (q) avr_irq_register_notify(q, on_twi, 0);

    FILE *f = fopen(argv[2], "r");
    char line[128];
    while (f && fgets(line, sizeof line, f) && nev < 20000) {
        unsigned long long t; char k; int a, b = 0;
        if (sscanf(line, "%llu %c %d %d", &t, &k, &a, &b) >= 3) ev[nev++] = (ev_t){t * 16, k, a, b};
    }
    if (f) fclose(f);
    uint64_t end = strtoull(argv[3], 0, 10) * 16;
    uint8_t last[sizeof watch];
    memset(last, 0, sizeof last);
    uint8_t *cov = calloc(1, 0x8000 / 2);
    int i = 0, st = cpu_Running;
    while (avr->cycle < end) {
        while (i < nev && ev[i].t <= avr->cycle) {
            ev_t *e = &ev[i++];
            if (e->k == 'P') {
                char port = e->a < 8 ? 'D' : e->a < 14 ? 'B' : 'C';
                int bit = e->a < 8 ? e->a : e->a < 14 ? e->a - 8 : e->a - 14;
                avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), bit), e->b);
            } else if (e->k == 'A') {
                avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, e->a), e->b);
            } else if (e->k == 'S' && rxt - rxh < sizeof rxq) rxq[rxt++ % sizeof rxq] = e->a;
        }
        if (rxh != rxt && uart_xon && (avr->data[0xC1] & 0x10))
            avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT), rxq[rxh++ % sizeof rxq]);
        if (avr->pc < 0x8000) cov[avr->pc / 2] = 1;
        st = avr_run(avr);
        for (unsigned w = 0; w < sizeof watch; w++) {
            uint8_t v = avr->data[watch[w]];
            if (v != last[w]) { last[w] = v; printf("%llu R %u %u\n", US(avr->cycle), watch[w], v); }
        }
        if (st == cpu_Done || st == cpu_Crashed) { printf("%llu X %d\n", US(avr->cycle), st); break; }
    }
    avr_eeprom_desc_t d = {.ee = 0, .offset = 0, .size = 1024};
    avr_ioctl(avr, AVR_IOCTL_EEPROM_GET, &d);
    if (d.ee) { uint32_t h = 2166136261u; for (int k = 0; k < 1024; k++) h = (h ^ d.ee[k]) * 16777619u; printf("%llu E %u\n", US(avr->cycle), h); }
    if (argc > 4) { f = fopen(argv[4], "wb"); if (f) { fwrite(cov, 1, 0x4000, f); fclose(f); } }
    return 0;
}
