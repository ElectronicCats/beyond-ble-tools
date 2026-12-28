// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
#include "console.h"
#include "board.h"

#include "hw_types.h"
#include "hw_memmap.h"
#include "cpu.h"
#include "prcm.h"
#include "sys_ctrl.h"
#include "uart.h"
#include "gpio.h"

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = dst; const uint8_t *s = src;
    while (n--) *d++ = *s++;
    return dst;
}
void *memset(void *dst, int c, size_t n) {
    uint8_t *d = dst;
    while (n--) *d++ = (uint8_t)c;
    return dst;
}

void fpu_enable(void) {
    HWREG(0xE000ED88) |= (0xFUL << 20);              // SCB->CPACR
    __asm volatile ("dsb\n isb");
}

void uart_init(void) {
    // UART0 is in the SERIAL power domain, GPIO in PERIPH: power both, or the
    // first UART access bus-faults.
    PRCMPowerDomainOn(PRCM_DOMAIN_SERIAL | PRCM_DOMAIN_PERIPH);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_SERIAL | PRCM_DOMAIN_PERIPH) != PRCM_DOMAIN_POWER_ON) {}
    PRCMPeripheralRunEnable(PRCM_PERIPH_UART0);
    PRCMPeripheralRunEnable(PRCM_PERIPH_GPIO);
    PRCMLoadSet();
    while (!PRCMLoadGet()) {}
    IOCPinTypeUart(UART0_BASE, PIN_UART0_RX, PIN_UART0_TX, IOID_UNUSED, IOID_UNUSED);
    UARTConfigSetExpClk(UART0_BASE, SysCtrlClockGet(), UART_BAUD,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTFIFOEnable(UART0_BASE);
    UARTEnable(UART0_BASE);
}

void uputc(char c) {
    if (c == '\n') UARTCharPut(UART0_BASE, '\r');
    UARTCharPut(UART0_BASE, c);
}
void uputs(const char *s) { while (*s) uputc(*s++); }
void uputhex32(uint32_t v) {
    static const char H[] = "0123456789ABCDEF";
    uputs("0x");
    for (int i = 28; i >= 0; i -= 4) uputc(H[(v >> i) & 0xF]);
}
void uputdec(uint32_t v) {
    char b[11]; int n = 0;
    do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) uputc(b[--n]);
}

volatile char jtag_line[64] __attribute__((used));
volatile uint32_t jtag_flag __attribute__((used));

bool console_stop_requested(void) {
    if (jtag_flag == 2) { jtag_flag = 0; return true; }
    return UARTCharsAvail(UART0_BASE);
}

int ugets(char *buf, int maxlen) {
    int n = 0;
    for (;;) {
        if (jtag_flag == 1) {                  // line delivered over JTAG
            for (n = 0; n < maxlen - 1 && n < (int)sizeof jtag_line && jtag_line[n]; n++)
                buf[n] = jtag_line[n];
            jtag_flag = 0;
            buf[n] = '\0';
            uputs(buf); uputs(" [jtag]\n");
            return n;
        }
        if (jtag_flag == 2) jtag_flag = 0;     // stop with nothing running
        int32_t c = UARTCharGetNonBlocking(UART0_BASE);
        if (c < 0) { CPUdelay(50); continue; }
        if (c == '\r' || c == '\n') { uputc('\n'); break; }
        if (c == 0x7F || c == '\b') { if (n > 0) { n--; uputs("\b \b"); } continue; }
        if (c < ' ' || c > '~') continue;
        if (n < maxlen - 1) { buf[n++] = (char)c; uputc((char)c); }
    }
    buf[n] = '\0';
    return n;
}

static const char *skip_sp(const char *p) { while (*p == ' ') p++; return p; }
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
int parse_hex32(const char **pp, uint32_t *out) {
    const char *p = skip_sp(*pp);
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
    uint32_t v = 0; int n = 0;
    for (int h; n < 8 && (h = hexval(*p)) >= 0; p++, n++) v = (v << 4) | (uint32_t)h;
    if (!n) return 0;
    *pp = p; *out = v;
    return 1;
}
int parse_dec(const char **pp, uint32_t *out) {
    const char *p = skip_sp(*pp);
    uint32_t v = 0; int n = 0;
    for (; *p >= '0' && *p <= '9'; p++, n++) v = v * 10 + (uint32_t)(*p - '0');
    if (!n) return 0;
    *pp = p; *out = v;
    return 1;
}
int kw(const char **pp, const char *k) {
    const char *p = skip_sp(*pp);
    int i = 0;
    for (; k[i]; i++) if (p[i] != k[i]) return 0;
    if (p[i] != ' ' && p[i] != '\0') return 0;
    *pp = p + i;
    return 1;
}

void led_init(void) {
    GPIO_setOutputEnableDio(PIN_LED, GPIO_OUTPUT_ENABLE);
    GPIO_writeDio(PIN_LED, 0);
}
void led_set(bool on) { GPIO_writeDio(PIN_LED, on ? 1 : 0); }
