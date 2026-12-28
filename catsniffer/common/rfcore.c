// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
#include "rfcore.h"
#include "console.h"

#include "hw_types.h"
#include "hw_memmap.h"
#include "hw_rfc_dbell.h"
#include "hw_rfc_pwr.h"
#include "hw_aon_rtc.h"
#include "hw_prcm.h"
#include "cpu.h"
#include "prcm.h"
#include "osc.h"
#include "rf_patch_cpe_prop.h"
#ifdef RFCORE_WITH_IQDUMP
#include "rf_patch_mce_iqdump.h"
#endif

#define RF_CMD0 0x0607                       // immediate: RF core RAM clock control

uint32_t rf_submit(uint32_t raw_cmd) {
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDR) = raw_cmd;
    while (!HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG)) {}
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
    return HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDSTA);
}

uint32_t rf_submit_to(uint32_t raw_cmd, uint32_t spins) {
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDR) = raw_cmd;
    while (spins--) {
        if (HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG)) {
            HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
            return HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDSTA);
        }
        CPUdelay(160);
    }
    return 0xDEAD0000;
}

uint16_t rf_run_op(rfc_radioOp_t *op, uint32_t spin) {
    volatile rfc_radioOp_t *v = (volatile rfc_radioOp_t *)op;
    v->status = IDLE;
    rf_submit((uint32_t)op);
    while (spin--) {
        uint16_t s = v->status;
        if (s != IDLE && s != PENDING && s != ACTIVE) return s;
        CPUdelay(1600);                      // ~100 us
    }
    return v->status;
}

uint16_t rf_start_op(rfc_radioOp_t *op) {
    volatile uint16_t *st = &((volatile rfc_radioOp_t *)op)->status;
    *st = IDLE;
    rf_submit((uint32_t)op);
    uint16_t s = IDLE;
    for (uint32_t w = 0; w < 1000; w++) {
        s = *st;
        if (s != IDLE && s != PENDING) break;
        CPUdelay(160);
    }
    return s;
}

void rf_abort(void) {
    rf_submit(CMDR_DIR_CMD(CMD_ABORT));
    CPUdelay(16000);
}

const char *op_status_name(uint16_t s) {
    switch (s) {
    case IDLE:              return "IDLE";
    case PENDING:           return "PENDING";
    case ACTIVE:            return "ACTIVE";
    case DONE_OK:           return "DONE_OK";
    case DONE_ABORT:        return "DONE_ABORT";
    case PROP_DONE_OK:      return "PROP_DONE_OK";
    case PROP_DONE_STOPPED: return "PROP_DONE_STOPPED";
    case PROP_DONE_ABORT:   return "PROP_DONE_ABORT";
    case PROP_ERROR_RXBUF:  return "PROP_ERROR_RXBUF";
    case PROP_ERROR_TXUNF:  return "PROP_ERROR_TXUNF";
    default:                return op_is_error(s) ? "ERROR" : "OTHER";
    }
}

void print_op(const char *label, uint16_t s) {
    uputs(label); uputs(": "); uputs(op_status_name(s));
    uputs(" ("); uputhex32(s); uputs(")\n");
}

static bool mode_set;

void rf_core_start(bool mce_iqdump) {
    // Fresh power cycle: the MCE fetches its RAM patch only at boot.
    PRCMPowerDomainOff(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_OFF) {}
    PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_ON) {}
    // ARM enables only the CPE clocks; MDM/RFE RAM clocks come from RF_CMD0.
    HWREG(RFC_PWR_NONBUF_BASE + RFC_PWR_O_PWMCLKEN) =
        RFC_PWR_PWMCLKEN_CPERAM | RFC_PWR_PWMCLKEN_CPE | RFC_PWR_PWMCLKEN_RFC;
    CPUdelay(1600);
    cleanPropPatch();
    rf_patch_cpe_prop();
    if (mce_iqdump) {
#ifdef RFCORE_WITH_IQDUMP
        rf_submit_to(CMDR_DIR_CMD_2BYTE(RF_CMD0, RFC_PWR_PWMCLKEN_MDMRAM | RFC_PWR_PWMCLKEN_RFERAM), 50000);
        rf_patch_mce_iqdump();
        rf_submit_to(CMDR_DIR_CMD_2BYTE(RF_CMD0, 0), 50000);
#else
        uputs("rf_core_start: built without RFCORE_WITH_IQDUMP\n");
#endif
    }

    // XOSC_HF: selecting it only starts the crystal; switch explicitly.
    if (OSCClockSourceGet(OSC_SRC_CLK_HF) != OSC_XOSC_HF) {
        OSCClockSourceSet(OSC_SRC_CLK_HF, OSC_XOSC_HF);
        while (!OSCHfSourceReady()) {}
        OSCHfSourceSwitch();
    }
    if (!mode_set) {                         // CPE firmware select (else ERROR_NO_SETUP)
        HWREG(PRCM_BASE + PRCM_O_RFCMODESEL) = RF_MODE_PROPRIETARY_2_4;
        mode_set = true;
    }
    // RTC tick to the RF core: without it CMD_SYNC_START_RAT hangs ACTIVE.
    HWREG(AON_RTC_BASE + AON_RTC_O_CTL) |= AON_RTC_CTL_EN | AON_RTC_CTL_RTC_UPD_EN;
    (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
    (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
    rf_submit_to(CMDR_DIR_CMD_1BYTE(CMD_BUS_REQUEST, 1), 50000);  // CPE access to system SRAM
}

uint8_t rf_lodiv_for_khz(uint32_t khz) {
    return khz >= 861000 ? 5 : khz >= 287000 ? 10 : 30;
}

uint16_t rf_tune(rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t *setup, uint32_t khz) {
    uint16_t s;
    setup->commandNo = CMD_PROP_RADIO_DIV_SETUP;
    setup->condition.rule = COND_NEVER;      // COND_ALWAYS w/o pNextOp = ERROR_POINTER
    setup->centerFreq = (uint16_t)(khz / 1000);
    setup->loDivider = rf_lodiv_for_khz(khz);
    s = rf_run_op((rfc_radioOp_t *)setup, 20000);
    print_op("SETUP", s);
    if (s != PROP_DONE_OK) { rf_abort(); return op_is_error(s) ? s : 0x0800 | s; }

    static rfc_CMD_SYNC_START_RAT_t rat;     // RAT must run or prop RX ignores sync
    memset(&rat, 0, sizeof rat);
    rat.commandNo = CMD_SYNC_START_RAT;
    rat.startTrigger.triggerType = TRIG_NOW;
    rat.condition.rule = COND_NEVER;
    s = rf_run_op((rfc_radioOp_t *)&rat, 20000);
    print_op("SYNC_START_RAT", s);
    if (op_is_error(s)) return s;

    static rfc_CMD_FS_t fs;
    memset(&fs, 0, sizeof fs);
    fs.commandNo = CMD_FS;
    fs.condition.rule = COND_NEVER;
    fs.frequency = (uint16_t)(khz / 1000);
    fs.fractFreq = (uint16_t)(((khz % 1000) * 65536UL) / 1000);
    s = rf_run_op((rfc_radioOp_t *)&fs, 20000);
    print_op("FS", s);
    return s;
}
