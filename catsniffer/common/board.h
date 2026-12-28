// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// CatSniffer v3 (CC1352P7) board map, from the official KiCad files.
//   UART0 RX = DIO_12, TX = DIO_13 -> RP2040 USB-CDC bridge
//   LED4 (blue) = DIO_24, active high
//   BOOT button = DIO_15, active low (CCFG bootloader backdoor, see common.mk)
//   The antenna RF switch (CTF1..3) is driven by the RP2040, not the CC1352.
#ifndef BOARD_H
#define BOARD_H

#include "ioc.h"

#ifndef PIN_LED
#define PIN_LED        IOID_24
#endif
#define PIN_UART0_RX   IOID_12
#define PIN_UART0_TX   IOID_13

#ifndef UART_BAUD
#define UART_BAUD      921600           // verified through the RP2040 bridge
#endif

#endif
