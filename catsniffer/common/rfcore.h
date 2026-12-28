// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// RF core bring-up and radio-op helpers for bare-metal CC1352P7 apps.
// Every step here was required on real hardware (see AGENTS.md); dropping one
// fails silently (RX never fills, SYNC_START_RAT hangs, BusFaults, ...).
#ifndef RFCORE_H
#define RFCORE_H

#include <stdint.h>
#include <stdbool.h>

#include "rf_common_cmd.h"
#include "rf_prop_cmd.h"
#include "rf_prop_mailbox.h"
#include "rf_data_entry.h"
#include "rf_mailbox.h"

// Doorbell
uint32_t rf_submit(uint32_t raw_cmd);                     // waits for the ack
uint32_t rf_submit_to(uint32_t raw_cmd, uint32_t spins);  // 0xDEAD0000 on timeout
// Run a radio op to completion (spin x ~100 us). Not for endless ops.
uint16_t rf_run_op(rfc_radioOp_t *op, uint32_t spin);
// Start an endless op (RX/TX with TRIG_NEVER): returns once it left PENDING.
uint16_t rf_start_op(rfc_radioOp_t *op);
void     rf_abort(void);

const char *op_status_name(uint16_t s);
static inline bool op_is_error(uint16_t s) { return (s & 0x0800) != 0; }  // never test equality
void print_op(const char *label, uint16_t s);

// Power-cycle the RF core and boot it the TI-driver way: CPE prop patch, and
// optionally the MCE IQ-dump patch loaded via RF_CMD0 (ARM-written MDMRAM
// stays empty). Then XOSC_HF, prop mode, RTC_UPD_EN and CMD_BUS_REQUEST.
void rf_core_start(bool mce_iqdump);

// loDivider for a frequency (documented dividers; < ~145 MHz cannot lock).
uint8_t rf_lodiv_for_khz(uint32_t khz);

// Fill in centerFreq/loDivider/commandNo for khz, run the setup, start the RAT
// (CMD_SYNC_START_RAT) and lock the synth (CMD_FS). Caller fills the rest of
// *setup (modulation, rate, txPower, pRegOverride, ...). Returns the first
// failing status, or DONE_OK.
uint16_t rf_tune(rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t *setup, uint32_t khz);

#endif
