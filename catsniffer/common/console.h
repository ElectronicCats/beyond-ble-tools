// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// UART console, number parsing, LED and the two libc functions a
// freestanding build needs.
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void uart_init(void);
void uputc(char c);
void uputs(const char *s);
void uputhex32(uint32_t v);
void uputdec(uint32_t v);
int  ugets(char *buf, int maxlen);   // blocking line input with echo; also takes
                                     // a line from the JTAG mailbox
// JTAG mailbox: a debugger writes a command line into jtag_line and then sets
// jtag_flag = 1 (run line) or 2 (stop the running operation). Lets tools
// drive the board without the Mac -> board serial direction, which the
// RP2040 bridge stops forwarding after sustained traffic (see AGENTS.md).
extern volatile char jtag_line[64];
extern volatile uint32_t jtag_flag;
bool console_stop_requested(void);  // UART byte waiting or jtag_flag == 2

// Parsers advance *pp past the token and return 1, or return 0 if absent.
int  parse_hex32(const char **pp, uint32_t *out);
int  parse_dec(const char **pp, uint32_t *out);
int  kw(const char **pp, const char *k);  // line starts with keyword?

void led_init(void);
void led_set(bool on);

void fpu_enable(void);                // CPACR CP10/CP11, needed by -mfloat-abi=hard

void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);

#endif
