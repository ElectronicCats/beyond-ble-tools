// SPDX-FileCopyrightText: 2026
// SPDX-License-Identifier: MIT
//
// CPE patch test app + interactive radio-core console.
// Target: CatSniffer v3 (CC1352P7) by default, or LP-CC1352P7-4.
//
// Boot: powers the RF core, loads the custom CPE patch from
// ../cpe_patch_compiler, runs self-tests, then drops into a console
// (UART_BAUD 8N1, default 921600) where every command round-trips through the radio core's
// Cortex-M0 via the RFC doorbell.

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "hw_types.h"
#include "hw_memmap.h"
#include "hw_rfc_dbell.h"

#include "setup.h"
#include "sys_ctrl.h"
#include "cpu.h"
#include "prcm.h"
#include "ioc.h"
#include "uart.h"
#include "gpio.h"

#include "cpe_patch.h"        // rf_patch_cpe_custom(), patchImageCpe[] (build output)
#include "custom_cmd_defs.h"  // CMD7_* command numbers and arg structs
#include "rf_patch_cpe_prop.h" // TI proprietary-mode CPE patch (CMD_PROP_* needs it)
#include "rf_patch_mce_wb_dsss.h"  // TI known-good MCE RAM patch (control)
#include "rf_patch_mce_iqdump.h" // TI MCE IQ-dump patch (SWRA571B)

#include "hw_rfc_pwr.h"       // RFC_PWR_O_PWMCLKEN (CPE/CPERAM/RF core clocks)

#include "osc.h"              // XOSC_HF switch (synth reference)
#include "hw_aon_rtc.h"        // AON_RTC CTL.RTC_UPD_EN (RTC tick to RF core for RAT sync)
#include "rf_data_entry.h"    // rfc_dataEntryPartial_t (IQ capture queue)
#include "rf_common_cmd.h"    // rfc_CMD_FS_t / rfc_CMD_TX_TEST_t / CMD_ABORT (CPE ROM ops)
#include "rf_prop_cmd.h"      // rfc_CMD_PROP_RADIO_SETUP_PA_t
#include "rf_prop_mailbox.h"  // PROP_DONE_* status codes (0x34xx)

#include "hw_prcm.h"          // PRCM_O_RFCMODESEL (CPE protocol firmware select)

// ============================================================
// Board pins
//  - CatSniffer v3: LED4 = DIO_24 (active high), UART0 RX=DIO_12/TX=DIO_13
//    bridged to USB by the RP2040 (set via -DPIN_LED_RED in the Makefile)
//  - LP-CC1352P7-4: red LED = DIO_6
// ============================================================
#ifndef PIN_LED_RED
#define PIN_LED_RED IOID_6
#endif
#define PIN_UART0_RX   IOID_12   // to bridge (RP2040 GPIO0) / XDS110
#define PIN_UART0_TX   IOID_13   // to bridge (RP2040 GPIO1) / XDS110

// CMDSTA result codes (as returned by the CPE patch, see patch_custom_cmd.c)
#define CMDSTA_DONE            0x01
#define CMDSTA_ILLEGAL_POINTER 0x81
#define CMDSTA_UNKNOWN_COMMAND 0x82
#define CMDSTA_PAR_ERROR       0x87

// ============================================================
// Minimal libc (freestanding build)
// ============================================================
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

// ============================================================
// UART console (UART_BAUD 8N1, default 921600)
// ============================================================
#ifndef UART_BAUD
#define UART_BAUD 921600                  // override: make UART_BAUD=115200
#endif
static void uart_init(void) {
    // UART0 lives in the SERIAL power domain, GPIO in PERIPH (see prcm.h).
    // Powering only PERIPH leaves UART0 unpowered -> BusFault on first access.
    PRCMPowerDomainOn(PRCM_DOMAIN_SERIAL | PRCM_DOMAIN_PERIPH);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_SERIAL | PRCM_DOMAIN_PERIPH) !=
           PRCM_DOMAIN_POWER_ON) {}

    PRCMPeripheralRunEnable(PRCM_PERIPH_UART0);
    PRCMPeripheralRunEnable(PRCM_PERIPH_GPIO);
    PRCMLoadSet();
    while (!PRCMLoadGet()) {}

    IOCPinTypeUart(UART0_BASE, PIN_UART0_RX, PIN_UART0_TX, IOID_UNUSED, IOID_UNUSED);

    UARTConfigSetExpClk(UART0_BASE, SysCtrlClockGet(), UART_BAUD,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);
}

static void uputc(char c) {
    if (c == '\n') UARTCharPut(UART0_BASE, '\r');
    UARTCharPut(UART0_BASE, c);
}
static void uputs(const char *s) { while (*s) uputc(*s++); }
static const char HEXD[] = "0123456789ABCDEF";
static void uputc_nib(uint32_t v) { uputc(HEXD[v & 0xF]); }
static void uputc_hex8(uint8_t v) { uputc(HEXD[v >> 4]); uputc(HEXD[v & 0xF]); }
static void uputhex32(uint32_t v) {
    uputs("0x");
    for (int i = 28; i >= 0; i -= 4) uputc_nib(v >> i);
}

// Polling line input with echo and backspace. Returns line length.
static int ugets(char *buf, int maxlen) {
    int n = 0;
    for (;;) {
        int32_t c = UARTCharGetNonBlocking(UART0_BASE);
        if (c < 0) { CPUdelay(50); continue; }
        if (c == '\r' || c == '\n') { uputc('\n'); break; }
        if (c == 0x7F || c == '\b') {
            if (n > 0) { n--; uputs("\b \b"); }
            continue;
        }
        if (c < ' ' || c > '~') continue;
        if (n < maxlen - 1) { buf[n++] = (char)c; uputc((char)c); }
    }
    buf[n] = '\0';
    return n;
}

// ============================================================
// Parsing helpers
// ============================================================
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static const char *skip_sp(const char *p) { while (*p == ' ') p++; return p; }
static int parse_hex32(const char **pp, uint32_t *out) {
    const char *p = skip_sp(*pp);
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
    uint32_t v = 0; int n = 0;
    while (n < 8) {
        int h = hexval(*p);
        if (h < 0) break;
        v = (v << 4) | (uint32_t)h; p++; n++;
    }
    if (n == 0) return 0;
    *pp = p;
    *out = v;
    return 1;
}
// If line starts with keyword (followed by space/end), advance past it.
static int kw(const char **pp, const char *k) {
    const char *p = *pp;
    int i = 0;
    while (k[i]) {
        if (p[i] != k[i]) return 0;
        i++;
    }
    if (p[i] != ' ' && p[i] != '\0') return 0;
    *pp = p + i;
    return 1;
}

// ============================================================
// LED
// ============================================================
static void led_init(void) {
    GPIO_setOutputEnableDio(PIN_LED_RED, GPIO_OUTPUT_ENABLE);
    GPIO_writeDio(PIN_LED_RED, 0);
}

// ============================================================
// RF core power + doorbell
// ============================================================
static void rf_power_on(void) {
    // Same sequence as TI's power driver + RFCClockEnable: the power domain
    // alone is not enough - PWMCLKEN must enable CPE/CPERAM/RF clocks or any
    // access to RFC RAM (0x2100xxxx) bus-faults.
    PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_ON) {}
    HWREG(RFC_PWR_NONBUF_BASE + RFC_PWR_O_PWMCLKEN) =
        RFC_PWR_PWMCLKEN_CPERAM | RFC_PWR_PWMCLKEN_CPE | RFC_PWR_PWMCLKEN_RFC;
    CPUdelay(100);
}

// Submit a doorbell command and wait for the CPE ack.
// Returns the CMDSTA result of the command.
// (Same idiom as the RF driver's RF_dbellSubmitCmdAsync/RF_dbellSyncOnAck.)
static uint32_t rf_submit(uint32_t raw_cmd) {
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDR) = raw_cmd;
    while (!HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG)) {}
    HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFACKIFG) = 0;
    return HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDSTA);
}

static uint32_t cmdsta_code(uint32_t sta) { return sta & 0xFF; }
static const char *cmdsta_name(uint32_t sta) {
    switch (cmdsta_code(sta)) {
    case CMDSTA_DONE:            return "Done";
    case CMDSTA_ILLEGAL_POINTER: return "IllegalPointer";
    case CMDSTA_UNKNOWN_COMMAND: return "UnknownCommand";
    case CMDSTA_PAR_ERROR:       return "ParError";
    default:                     return "OTHER";
    }
}
static void print_sta(uint32_t sta) {
    uputs("CMDSTA="); uputhex32(sta);
    uputs(" ("); uputs(cmdsta_name(sta)); uputs(")");
}

// ============================================================
// CMD7 custom commands (handlers live in the CPE patch!)
// ============================================================
static union command_7_args g_cmd  __attribute__((aligned(4)));
static uint32_t g_scratch;

static uint32_t cmd_echo(uint16_t arg) {
    g_cmd.echo_test.commandNo = CMD7_ECHO_TEST;
    g_cmd.echo_test.arg = arg;
    return rf_submit((uint32_t)&g_cmd);
}

static uint32_t cmd_mem_read(uint32_t addr, uint8_t width, uint32_t *out) {
    g_cmd.mem_read.commandNo = CMD7_MEM_READ;
    g_cmd.mem_read.width = width;
    g_cmd.mem_read.reserved0 = 0;
    g_cmd.mem_read.addr = addr;
    g_cmd.mem_read.value_out = 0xDEADBEEF;
    uint32_t sta = rf_submit((uint32_t)&g_cmd);
    *out = g_cmd.mem_read.value_out;   // written by the CPE patch
    return sta;
}

static uint32_t cmd_mem_write(uint32_t addr, uint8_t width, uint32_t value) {
    g_cmd.mem_write.commandNo = CMD7_MEM_WRITE;
    g_cmd.mem_write.width = width;
    g_cmd.mem_write.reserved0 = 0;
    g_cmd.mem_write.addr = addr;
    g_cmd.mem_write.value = value;
    return rf_submit((uint32_t)&g_cmd);
}

// Array read/write use an inline data buffer right after the 8-byte header
// (see struct cmd_mem_array_*_args). MAX_ARRAY bytes + header, word aligned.
#define MAX_ARRAY 240
static uint8_t g_blk[8 + MAX_ARRAY] __attribute__((aligned(4)));

static uint32_t cmd_array_read(uint32_t addr, uint16_t len) {
    g_blk[0] = (uint8_t)(CMD7_MEM_ARRAY_READ & 0xFF);
    g_blk[1] = (uint8_t)(CMD7_MEM_ARRAY_READ >> 8);
    g_blk[2] = (uint8_t)(len & 0xFF); g_blk[3] = (uint8_t)(len >> 8);
    *(uint32_t *)(g_blk + 4) = addr;
    return rf_submit((uint32_t)g_blk);   // data lands at g_blk+8
}

static uint32_t cmd_array_fill(uint32_t addr, uint8_t byte, uint16_t len) {
    g_blk[0] = (uint8_t)(CMD7_MEM_ARRAY_WRITE & 0xFF);
    g_blk[1] = (uint8_t)(CMD7_MEM_ARRAY_WRITE >> 8);
    g_blk[2] = (uint8_t)(len & 0xFF); g_blk[3] = (uint8_t)(len >> 8);
    *(uint32_t *)(g_blk + 4) = addr;
    for (int i = 0; i < len; i++) g_blk[8 + i] = byte;
    return rf_submit((uint32_t)g_blk);
}

static uint32_t cmd_force_crash(void) {
    g_cmd.echo_test.commandNo = CMD7_FORCE_CRASH;
    g_cmd.echo_test.arg = 0;
    return rf_submit((uint32_t)&g_cmd);
}

// ============================================================
// Real radio operations (handled by the CPE ROM - no patch needed)
// Sequence: XOSC_HF on -> FS_POWERUP (overrides) -> FS -> TX_TEST (CW)
// Values ported from the user's rfCarrierWave syscfg (2.4 GHz carrier).
// ============================================================
// Sub-GHz DIV setup (0x3807) - values from SysConfig-generated config for
// LP_CC1352P7_4 (rfCarrierWave example, 902 MHz 2-GFSK 50 kbps).
// txPower MUST be a valid raw PA value (0x9413) - 0xFFFF gives ERROR_PAR.
static uint32_t pOverrides[] = {
    ADI_2HALFREG_OVERRIDE(0, 16, 0x8, 0x8, 17, 0x1, 0x1),  // PA ramp time
    HW_REG_OVERRIDE(0x609C, 0x001C),                       // AGC ref level
    (uint32_t)0x000688A3,
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),                 // IF amp antialias
    HW_REG_OVERRIDE(0x6028, 0x001A),                       // PA ramp-down wait
    (uint32_t)0x00F788D3,                                  // DCDC tx peak
    (uint32_t)0xFFFFFFFF
};

static rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t opSetup;
static rfc_CMD_FS_POWERUP_t  opFsPu;
static rfc_CMD_FS_t          opFs;
static rfc_CMD_TX_TEST_t     opTx;
static rfc_CMD_FS_POWERDOWN_t opFsPd;
static bool xosc_hf_on = false;
static bool mode_set = false;

static const char *op_status_name(uint16_t s) {
    switch (s) {
    case IDLE:      return "IDLE";
    case PENDING:   return "PENDING";
    case ACTIVE:    return "ACTIVE";
    case SKIPPED:   return "SKIPPED";
    case DONE_OK:   return "DONE_OK";
    case DONE_ABORT: return "DONE_ABORT";
    case PROP_DONE_OK: return "PROP_DONE_OK";
    case PROP_DONE_STOPPED: return "PROP_DONE_STOPPED";
    case PROP_DONE_ABORT: return "PROP_DONE_ABORT";
    default:        return (s & 0x0800) ? "ERROR" : "OTHER";
    }
}

// TI status convention: error codes have bit 0x800 set (0x08xx / 0x38xx).
static bool op_is_error(uint16_t s) { return (s & 0x0800) != 0; }

// Submit a radio operation (doorbell pointer command) and wait for it to
// leave IDLE/PENDING/ACTIVE. Returns the final status word.
static uint16_t rf_run_op(rfc_radioOp_t *op, uint32_t spin) {
    volatile rfc_radioOp_t *v = (volatile rfc_radioOp_t *)op;
    v->status = IDLE;
    rf_submit((uint32_t)op);
    while (spin--) {
        uint16_t s = v->status;
        if (s != IDLE && s != PENDING && s != ACTIVE) return s;
        CPUdelay(1600);   // ~100 us
    }
    return v->status;
}

static void use_xosc_hf(void) {
    if (xosc_hf_on) return;
    // Already switched (e.g. warm reset kept the analog domain)? Then there
    // is no pending switch and polling for it would never end.
    if (OSCClockSourceGet(OSC_SRC_CLK_HF) == OSC_XOSC_HF) {
        xosc_hf_on = true;
        return;
    }
    // TI's OSCHF flow: selecting XOSC_HF only STARTS the crystal; the actual
    // switch must be triggered separately once PENDINGSCLKHFSWITCHING sets.
    OSCClockSourceSet(OSC_SRC_CLK_HF, OSC_XOSC_HF);
    while (!OSCHfSourceReady()) {}   // wait for crystal stable
    OSCHfSourceSwitch();             // execute the switch
    xosc_hf_on = true;
}

// Swap in the TI prop patch (full re-apply: image may have been overwritten
// by the custom patch). Required before any CMD_PROP_* radio operation.
static void load_prop_patch(void) {
    cleanPropPatch();          // resets the "already applied" guard
    rf_patch_cpe_prop();
}

// Start an unmodulated carrier (default 988 = 2440 MHz; 1B1 = 433.92 MHz).
// noinline + external: callable from GDB over JTAG.
__attribute__((noinline)) void do_carrier(const char *p) {
    uint32_t freq = 0x988;
    parse_hex32(&p, &freq);   // optional: integer frequency in MHz (hex)

    load_prop_patch();
    use_xosc_hf();
    uputs("prop patch + XOSC_HF on\n");
    uint16_t s;

    // CPE must run the proprietary-mode firmware and see a radio setup
    // command before any FS/TX op (else ERROR_NO_SETUP 0x0807).
    if (!mode_set) {
        HWREG(PRCM_BASE + PRCM_O_RFCMODESEL) = RF_MODE_PROPRIETARY_2_4;
        mode_set = true;
    }

    memset(&opSetup, 0, sizeof opSetup);
    opSetup.commandNo = CMD_PROP_RADIO_DIV_SETUP;
    opSetup.condition.rule = COND_NEVER;   // no chained op - COND_ALWAYS w/o pNextOp = ERROR_POINTER
    // All values verbatim from the generated rfCarrierWave syscfg
    opSetup.modulation.modType = 1;         // 2-GFSK
    opSetup.modulation.deviation = 0x64;
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = 0x8000;
    opSetup.symbolRate.decimMode = 0;
    opSetup.rxBw = 0x51;
    opSetup.preamConf.nPreamBytes = 4;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.formatConf.bMsbFirst = 1;
    opSetup.config.biasMode = 1;
    opSetup.txPower = 0x9413;               // raw PA value (0xFFFF = ERROR_PAR)
    // 2.4 GHz variant (freq >= 2400): values from CC26X2R1 rfCarrierWave
    // SysConfig (same radio core; loDivider=0 for the 2.4G band, txPower
    // 0x7217 is the default-PA raw value).
    if (freq >= 2400) {
        opSetup.modulation.deviation = 0xC8;
        opSetup.symbolRate.rateWord = 0x10000;
        opSetup.rxBw = 0x59;
        opSetup.config.biasMode = 0;
        opSetup.txPower = 0x7217;
        opSetup.centerFreq = (uint16_t)freq;
        opSetup.intFreq = 0x0800;
        opSetup.loDivider = 0;
    } else {
        opSetup.centerFreq = (uint16_t)freq;  // 433 MHz band
        opSetup.intFreq = 0x8000;
        opSetup.loDivider = 0x0A;
    }
    opSetup.pRegOverride = pOverrides;
    s = rf_run_op((rfc_radioOp_t *)&opSetup, 20000);
    uputs("RADIO_SETUP: "); uputs(op_status_name(s));
    uputs(" ("); uputhex32(s); uputs(")\n");
    if (op_is_error(s)) return;

    memset(&opFs, 0, sizeof opFs);
    opFs.commandNo = CMD_FS;
    opFs.condition.rule = COND_NEVER;
    opFs.frequency = (uint16_t)freq;
    opFs.fractFreq = (freq >= 2400) ? 0 : 0xEB9A;  // .9219 MHz frac for 433 phy
    s = rf_run_op((rfc_radioOp_t *)&opFs, 20000);
    uputs("FS (freq "); uputhex32(freq); uputs(" MHz): ");
    uputs(op_status_name(s)); uputs(" ("); uputhex32(s); uputs(")\n");
    if (op_is_error(s)) return;

    memset(&opTx, 0, sizeof opTx);
    opTx.commandNo = CMD_TX_TEST;
    opTx.condition.rule = COND_NEVER;
    opTx.config.bUseCw = 1;
    opTx.config.bFsOff = 1;
    opTx.config.whitenMode = 2;
    opTx.txWord = 0xABCD;
    opTx.syncWord = 0x930B51DE;
    opTx.endTrigger.triggerType = TRIG_NEVER;   // run until aborted
    s = rf_run_op((rfc_radioOp_t *)&opTx, 20000);
    uputs("TX_TEST: "); uputs(op_status_name(s));
    uputs(s == ACTIVE ? " - carrier running (abort with 'ab')\n" : "\n");
}

// Abort the running operation and power the synth down.
static void do_abort(void) {
    rf_submit(CMDR_DIR_CMD(CMD_ABORT));
    CPUdelay(16000);
    memset(&opFsPd, 0, sizeof opFsPd);
    opFsPd.commandNo = CMD_FS_POWERDOWN;
    uint16_t s = rf_run_op((rfc_radioOp_t *)&opFsPd, 20000);
    uputs("ABORT sent, FS_POWERDOWN: "); uputs(op_status_name(s)); uputs("\n");
}

// ============================================================
// IQ capture via TI's MCE IQ-dump patch (SWRA571B, IQFifoBlind)
// ============================================================
#define IQ_PAIRS     1024                 // ~21 ms at 50 kSps
#define IQ_HDR       16                   // header slack (app note: 12)
#define RF_CMD0      0x0607               // immediate clock-control command

static uint32_t pOverridesIq[] = {
    MCE_RFE_OVERRIDE(1, 0, 2, 0, 4, 0),   // CC13x2 IQFifoBlind mode
    // SWRA571B / E2E reference list (sub-G, verbatim)
    (uint32_t)0x00F788D3,                                  // DCDC
    (uint32_t)0x4001405D,                                  // ANADIV sub1g
    (uint32_t)0x08141131,                                  // ANADIV
    ADI_2HALFREG_OVERRIDE(0, 16, 0x8, 0x8, 17, 0x1, 0x1),  // PA ramp
    HW_REG_OVERRIDE(0x609C, 0x001A),                       // AGC
    (uint32_t)0x000188A3,                                  // RSSI offset
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),                 // IF amp
    HW_REG_OVERRIDE(0x6028, 0x001A),                       // PA ramp-down
    (uint32_t)0x001082C3,                 // avoid internal FIFO overflow
    ADI_REG_OVERRIDE(0, 12, 0xF8),                         // PA trim max
    HW_REG_OVERRIDE(0x5328, 0x070D),      // TEST PATTERN (I=up, Q=down)
    (uint32_t)0xFFFFFFFF
};

static uint8_t iqEntry1[IQ_HDR + IQ_PAIRS * 3] __attribute__((aligned(4)));
static uint8_t iqEntry2[IQ_HDR + IQ_PAIRS * 3] __attribute__((aligned(4)));
static uint8_t iqEntry3[IQ_HDR + IQ_PAIRS * 3] __attribute__((aligned(4)));
static uint8_t iqEntry4[IQ_HDR + IQ_PAIRS * 3] __attribute__((aligned(4)));
static dataQueue_t iqQueue;
static rfc_CMD_PROP_RX_t opRx;
static rfc_propRxOutput_t iqRxStats;
#define IQ_NBIG 30                        // streamed entries (32 x 3072 B = 96 KB)
#define IQ_ENT (12 + IQ_PAIRS * 3)         // one partial entry (header + data)
uint8_t iqBig[IQ_NBIG * IQ_ENT] __attribute__((aligned(4)));
volatile uint32_t iq_big_n;
static volatile bool iq_done;

// Capture IQ_PAIRS sample pairs into iqEntry1. GDB-callable.
static uint32_t rf_submit_to(uint32_t raw_cmd, uint32_t spins);
// ---- on-M4 NBFM demodulator (bit13) ----
// atan2 approximation, max error ~0.0015 rad (Rajan et al. 3rd-order).
static float fast_atan2f(float y, float x) {
    const float PI = 3.14159265f, PI_2 = 1.57079633f;
    float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float a = (ax > ay) ? ay / ax : ax / ay;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = PI_2 - r;
    if (x < 0) r = PI - r;
    if (y < 0) r = -r;
    return r;
}
static float fm_pi, fm_pq;                 // previous IQ sample (state across entries)
static float fm_dc;                        // slow carrier-offset (DC) tracker
static int16_t *fm_out;                    // audio out (int16, 25 kHz)
static uint32_t fm_n, fm_max;
static float fm_acc; static int fm_half;
static inline int s12(int v) { return (v & 0x800) ? v - 4096 : v; }
static void fm_demod_block(const uint8_t *d, int pairs) {
    for (int k = 0; k < pairs; k++, d += 3) {
        float i = (float)s12(d[0] | ((d[1] & 0xF) << 8));
        float q = (float)s12((d[1] >> 4) | (d[2] << 4));
        float re = i * fm_pi + q * fm_pq;          // x[n] * conj(x[n-1])
        float im = q * fm_pi - i * fm_pq;
        fm_pi = i; fm_pq = q;
        float ang = fast_atan2f(im, re);           // rad/sample
        fm_dc += 0.0005f * (ang - fm_dc);          // remove carrier offset
        fm_acc += ang - fm_dc;
        if (++fm_half == 2) {                      // 50 -> 25 kHz (pair average)
            float v = fm_acc * 0.5f * 10430.4f * 4.0f;   // 32768/pi, x4 gain
            if (v > 32767.0f) v = 32767.0f;
            if (v < -32768.0f) v = -32768.0f;
            if (fm_n < fm_max) fm_out[fm_n++] = (int16_t)v;
            fm_acc = 0.0f; fm_half = 0;
        }
    }
}
uint32_t rfreg_read_imm(uint16_t addr, uint32_t *val);
// skip mask (bisect): bit0 = drop MCE_RFE_OVERRIDE word, bit1 = no MCE
// iqdump patch, bit2 = no override list at all, bit3 = mceMode 0,
// bit4 = TI wb_dsss MCE patch + mceMode 0 (known-good P7 config, control),
// bit5 = TI driver clock/patch-load sequence (RF_CMD0 around MCE copy).
static uint32_t iq_freq_khz;              // 0 = default 433.920 MHz
static uint32_t iq_lodiv;                 // 0 = auto from frequency
__attribute__((noinline)) void do_iq(uint32_t skip) {
    uint16_t s;

    // Clean-room: power-cycle the RF core like TI's driver does per session,
    // so the MCE boots fresh WITH the patch resident (the MCE only fetches
    // its patch at boot - hot-loading on a running MCE is ignored).
    PRCMPowerDomainOff(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_OFF) {}
    PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_ON) {}
    if (skip & 0x20) {
        // TI driver sequence (RF_applyRfCorePatch): only the CPE clocks from
        // the ARM side; MCE/RFE RAM clocks via RF_CMD0 around the patch copy.
        HWREG(RFC_PWR_NONBUF_BASE + RFC_PWR_O_PWMCLKEN) =
            RFC_PWR_PWMCLKEN_CPERAM | RFC_PWR_PWMCLKEN_CPE | RFC_PWR_PWMCLKEN_RFC;
        CPUdelay(1600);
        cleanPropPatch();
        rf_patch_cpe_prop();
        uputs("RF_CMD0 on : "); print_sta(rf_submit_to(CMDR_DIR_CMD_2BYTE(RF_CMD0,
            RFC_PWR_PWMCLKEN_MDMRAM | RFC_PWR_PWMCLKEN_RFERAM), 50000)); uputs("\n");
    } else {
        HWREG(RFC_PWR_NONBUF_BASE + RFC_PWR_O_PWMCLKEN) =
            RFC_PWR_PWMCLKEN_CPERAM | RFC_PWR_PWMCLKEN_CPE | RFC_PWR_PWMCLKEN_RFC |
            RFC_PWR_PWMCLKEN_MDMRAM | RFC_PWR_PWMCLKEN_MDM | RFC_PWR_PWMCLKEN_RFERAM;
        CPUdelay(1600);
        cleanPropPatch();
        rf_patch_cpe_prop();
    }
    if (skip & 0x10) rf_patch_mce_wb_dsss();
    else if (!(skip & 2)) rf_patch_mce_iqdump();
    uputs("MCERAM[0..1] = "); uputhex32(HWREG(0x21008000)); uputs(" ");
    uputhex32(HWREG(0x21008004)); uputs("\n");
    if (skip & 0x20) {
        uputs("RF_CMD0 off: "); print_sta(rf_submit_to(CMDR_DIR_CMD_2BYTE(RF_CMD0, 0), 50000));
        uputs("\n");
    }
    pOverridesIq[0] = MCE_RFE_OVERRIDE(1, 0, (skip & 0x18) ? 0 : 2, 0, 4, 0);
    for (unsigned k = 0; pOverridesIq[k] != 0xFFFFFFFF; k++) {   // bit9: real IQ
        if (pOverridesIq[k] == HW_REG_OVERRIDE(0x5328, 0x070D) ||
            pOverridesIq[k] == HW_REG_OVERRIDE(0x5328, 0x070C))
            pOverridesIq[k] = HW_REG_OVERRIDE(0x5328, (skip & 0x200) ? 0x070C : 0x070D);
    }
    use_xosc_hf();
    uputs("RF core power-cycled, patches + XOSC on\n");
    if (skip & 0x100) {
        uputs("AON_RTC CTL before: "); uputhex32(HWREG(AON_RTC_BASE + AON_RTC_O_CTL));
        HWREG(AON_RTC_BASE + AON_RTC_O_CTL) |= AON_RTC_CTL_EN | AON_RTC_CTL_RTC_UPD_EN;
        (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);   // AON write sync
        (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
        uputs(" after: "); uputhex32(HWREG(AON_RTC_BASE + AON_RTC_O_CTL)); uputs("\n");
    }
    if (skip & 0x100) {
        uputs("BUS_REQUEST: "); print_sta(rf_submit_to(CMDR_DIR_CMD_1BYTE(CMD_BUS_REQUEST, 1), 50000));
        uputs("\n");
    }

    // Setup: SWRA571B API mods, SUB-G 433.92 (app-note native band)
    memset(&opSetup, 0, sizeof opSetup);
    opSetup.commandNo = CMD_PROP_RADIO_DIV_SETUP;
    opSetup.condition.rule = COND_NEVER;
    opSetup.modulation.modType = 1;
    opSetup.modulation.deviation = 0x19;      // 6.25 kHz (SWRA571B)
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = 0x2000;     // 12.5 kbps -> 50 kSps I/Q
    opSetup.symbolRate.decimMode = 0;
    opSetup.rxBw = 0x4D;                      // 38.9 kHz
    opSetup.preamConf.nPreamBytes = 4;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.formatConf.bMsbFirst = 0;         // SWRA571B: LSB first
    opSetup.config.biasMode = 1;
    opSetup.txPower = 0x9413;                 // sub-G PA (P7_4 gen value)
    opSetup.centerFreq = 0x1B1;               // 433.92 MHz
    opSetup.intFreq = 0x8000;
    opSetup.loDivider = 0x0A;                 // 10
    if (skip & 0x400) { opSetup.centerFreq = 0x398; opSetup.loDivider = 0x05; }  // bit10: 920 MHz
    if (iq_freq_khz) {
        opSetup.centerFreq = (uint16_t)(iq_freq_khz / 1000);
        opSetup.loDivider = iq_freq_khz >= 861000 ? 5 : iq_freq_khz >= 287000 ? 10 : 30;
        if (iq_lodiv) opSetup.loDivider = (uint8_t)iq_lodiv;   // research: force divider
        uputs("tune kHz="); uputhex32(iq_freq_khz);
        uputs(" loDivider="); uputhex32(opSetup.loDivider); uputs("\n");
    }
    opSetup.pRegOverride = (skip & 4) ? 0 : (skip & 1) ? &pOverridesIq[1] : pOverridesIq;
    uputs("iq skip mask="); uputhex32(skip); uputs("\n");
    s = rf_run_op((rfc_radioOp_t *)&opSetup, 20000);
    uputs("IQ SETUP: "); uputs(op_status_name(s));
    uputs(" ("); uputhex32(s); uputs(")\n");
    if (s != PROP_DONE_OK) {
        rf_submit(CMDR_DIR_CMD(CMD_ABORT));
        CPUdelay(16000);
        uputs("setup not done, aborted -> status "); uputhex32(opSetup.status); uputs("\n");
        return;
    }

    // Two linked partial-read entries
    memset(iqEntry1, 0, sizeof iqEntry1);
    memset(iqEntry2, 0, sizeof iqEntry2);
    memset(iqEntry3, 0, sizeof iqEntry3);
    memset(iqEntry4, 0, sizeof iqEntry4);
    if (skip & 0x100) {
        static rfc_CMD_SYNC_START_RAT_t opRat;
        memset(&opRat, 0, sizeof opRat);
        opRat.commandNo = CMD_SYNC_START_RAT;
        opRat.startTrigger.triggerType = TRIG_NOW;
        opRat.condition.rule = COND_NEVER;
        opRat.rat0 = 0;
        s = rf_run_op((rfc_radioOp_t *)&opRat, 20000);
        uputs("SYNC_START_RAT: "); uputs(op_status_name(s)); uputs(" ("); uputhex32(s); uputs(")\n");
    }
    // rf_data_entry.h layout: pNextEntry, status, config, length, pktStatus,
    // nextIndex, rxData. Partial-read Rx entry = type 3; header is 12 bytes.
    // Ring of 2 (default) or 4 (streaming, bit11) entries. With 2, the CPE
    // stops with RXBUF after the second entry even when the first was
    // recycled in time.
    // Streaming (bit11): IQ_NBIG fresh entries laid over iqBig. Measured: the
    // CPE never reuses entries recycled while the (endless) packet is open -
    // RX stops with RXBUF exactly at total ring capacity - so the whole
    // capture must fit in fresh entries.
    uint8_t *ring[4] = { iqEntry1, iqEntry2, iqEntry3, iqEntry4 };
    int nring = (skip & 0x1000) ? 4 : (skip & 0x800) ? IQ_NBIG : 2;
    if ((skip & 0x800) && !(skip & 0x1000)) memset(iqBig, 0, sizeof iqBig);
    for (int i = 0; i < nring; i++) {
        bool big = (skip & 0x800) && !(skip & 0x1000);
        uint8_t *me = big ? &iqBig[i * IQ_ENT] : ring[i];
        uint8_t *nx = big ? &iqBig[((i + 1) % nring) * IQ_ENT] : ring[(i + 1) % nring];
        rfc_dataEntryPartial_t *e = (rfc_dataEntryPartial_t *)me;
        e->pNextEntry = nx;
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_PARTIAL;
        e->config.lenSz = 0;
        e->config.irqIntv = 0;
        e->length = IQ_PAIRS * 3 + 4;         // SWRA571B: data + pktStatus/nextIndex
    }
    iqQueue.pCurrEntry = ((skip & 0x800) && !(skip & 0x1000)) ? iqBig : iqEntry1;
    iqQueue.pLastEntry = 0;

    // FS + unlimited-length RX
    memset(&opFs, 0, sizeof opFs);
    opFs.commandNo = CMD_FS;
    opFs.condition.rule = COND_NEVER;
    opFs.frequency = 0x1B1;
    opFs.fractFreq = 0xEB9A;                  // 433.92 MHz
    if (skip & 0x400) { opFs.frequency = 0x398; opFs.fractFreq = 0; }
    if (iq_freq_khz) {
        opFs.frequency = (uint16_t)(iq_freq_khz / 1000);
        opFs.fractFreq = (uint16_t)(((iq_freq_khz % 1000) * 65536UL) / 1000);
    }
    s = rf_run_op((rfc_radioOp_t *)&opFs, 20000);
    uputs("IQ FS: "); uputs(op_status_name(s)); uputs("\n");
    if (op_is_error(s)) return;

    memset(&opRx, 0, sizeof opRx);
    opRx.commandNo = CMD_PROP_RX;
    opRx.condition.rule = COND_NEVER;
    opRx.pktConf.bRepeatOk = 1;              // keep receiving
    opRx.pktConf.bVarLen = 1;                // variable length (SWRA571B/E2E)
    opRx.rxConf.bIncludeHdr = 1;             // E2E reference config
    opRx.syncWord = 0x930B51DE;
    opRx.maxPktLen = 0;                      // unlimited (SWRA571B)
    opRx.endTrigger.triggerType = TRIG_NEVER;
    opRx.pQueue = &iqQueue;
    if (skip & 0x80) {                        // TI reference RX flags (SWRA571 zip)
        opRx.pktConf.bRepeatOk = 0;
        opRx.pktConf.bUseCrc = 1;
        opRx.rxConf.bAppendStatus = 1;
    }
    memset(&iqRxStats, 0, sizeof iqRxStats);
    opRx.pOutput = (uint8_t *)&iqRxStats;
    // Endless RX: do NOT use rf_run_op (it waits up to 2 s for the op to end,
    // while the entries fill up unserviced). Submit and return once ACTIVE.
    opRx.status = IDLE;
    rf_submit((uint32_t)&opRx);
    for (uint32_t w = 0; w < 1000; w++) {
        s = *(volatile uint16_t *)&opRx.status;
        if (s != IDLE && s != PENDING) break;
        CPUdelay(160);
    }

    if (skip & 0x1000) {                      // bit12: recycle 4-entry ring, timed log
        static uint32_t t_fin[96], t_rec[96];
        fm_pi = fm_pq = fm_dc = fm_acc = 0.0f; fm_half = 0;
        fm_out = (int16_t *)iqBig; fm_n = 0; fm_max = sizeof iqBig / 2;
        uint32_t maxent = (skip & 0x4000) ? 0xFFFFFFFF : (skip & 0x2000) ? 90 : 64;
        static int16_t fm_blk[IQ_PAIRS / 2];
        uint16_t seq = 0;
        if (skip & 0x4000) {
            // bit14: live audio over UART. Frame = A5 5A seqLo seqHi + 512 x int16
            // (25 kHz). Any received byte stops the stream.
            while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
            uputs("FMSTREAM 25000 S16LE\n");
        }
        volatile rfc_dataEntryPartial_t *cur = (volatile rfc_dataEntryPartial_t *)iqEntry1;
        uint32_t got = 0, t = 0, t_end = 0;
        while ((t < 400000 || (skip & 0x4000)) && got < maxent) {
            if ((skip & 0x4000) && UARTCharsAvail(UART0_BASE)) break;
            if (cur->status == DATA_ENTRY_FINISHED) {
                if (got < 96) t_fin[got] = t;
                if (skip & 0x4000) {
                    fm_out = fm_blk; fm_n = 0; fm_max = IQ_PAIRS / 2;
                    fm_demod_block((const uint8_t *)&cur->rxData, IQ_PAIRS);
                } else if (skip & 0x2000)
                    fm_demod_block((const uint8_t *)&cur->rxData, IQ_PAIRS);
                else if (got < IQ_NBIG)
                    memcpy(&iqBig[got * IQ_PAIRS * 3], (const void *)&cur->rxData, IQ_PAIRS * 3);
                cur->nextIndex = 0;
                *(volatile uint16_t *)&cur->pktStatus = 0;
                cur->status = DATA_ENTRY_PENDING;
                if (got < 96) t_rec[got] = t;
                got++;
                cur = (volatile rfc_dataEntryPartial_t *)cur->pNextEntry;
                if (skip & 0x4000) {               // send after recycling the entry
                    const uint8_t *b = (const uint8_t *)fm_blk;
                    UARTCharPut(UART0_BASE, 0xA5); UARTCharPut(UART0_BASE, 0x5A);
                    UARTCharPut(UART0_BASE, seq & 0xFF); UARTCharPut(UART0_BASE, seq >> 8);
                    for (uint32_t k = 0; k < sizeof fm_blk; k++) UARTCharPut(UART0_BASE, b[k]);
                    seq++;
                }
            }
            if (!t_end && (*(volatile uint16_t *)&opRx.status & 0x0C00)) t_end = t;  // op ended
            if (t_end && t > t_end + 3000) break;
            CPUdelay(160);
            t++;
        }
        rf_submit(CMDR_DIR_CMD(CMD_ABORT));
        CPUdelay(16000);
        iq_big_n = got;
        if (skip & 0x4000) { for (int z = 0; z < 8; z++) UARTCharPut(UART0_BASE, 0); uputs("\nFMSTOP\n"); }
        uputs("recycle: got="); uputhex32(got);
        uputs(" rx.status="); uputhex32(opRx.status);
        uputs(" t_end="); uputhex32(t_end);
        uputs(" buffull="); uputhex32(iqRxStats.nRxBufFull);
        uputs(" audio="); uputhex32(fm_n); uputs("\n");
        for (uint32_t i = 0; i < got && i < 4; i++) {
            uputs("  e"); uputhex32(i); uputs(" fin@"); uputhex32(t_fin[i]);
            uputs(" rec@"); uputhex32(t_rec[i]); uputs("\n");
        }
        return;
    }
    if (skip & 0x800) {                       // bit11: stream IQ_NBIG entries
        rfc_dataEntryPartial_t *last = (rfc_dataEntryPartial_t *)&iqBig[(IQ_NBIG - 1) * IQ_ENT];
        for (uint32_t t = 0; t < 20000; t++) {   // up to ~2 s
            uint8_t st = *(volatile uint8_t *)&last->status;
            if (st == DATA_ENTRY_FINISHED || st == DATA_ENTRY_UNFINISHED) break;
            CPUdelay(1600);
        }
        rf_submit(CMDR_DIR_CMD(CMD_ABORT));
        CPUdelay(16000);
        uint32_t fin = 0, unf = 0;
        for (int i = 0; i < IQ_NBIG; i++) {
            uint8_t st = ((rfc_dataEntryPartial_t *)&iqBig[i * IQ_ENT])->status;
            if (st == DATA_ENTRY_FINISHED) fin++;
            else if (st == DATA_ENTRY_UNFINISHED) unf++;
        }
        iq_big_n = fin + unf;
        uputs("stream: finished="); uputhex32(fin);
        uputs(" unfinished="); uputhex32(unf);
        uputs(" rx.status="); uputhex32(opRx.status);
        uputs(" buffull="); uputhex32(iqRxStats.nRxBufFull);
        uputs("\nIQ stream in iqBig entries (dump over JTAG)\n");
        return;
    }
    // Wait for entry 1 to fill (~21 ms per entry at 50 kSps)
    for (uint32_t t = 0; t < 5000; t++) {
        if (((rfc_dataEntryPartial_t *)iqEntry1)->status == DATA_ENTRY_FINISHED) break;
        if ((skip & 0x40) && (t % 1000) == 0) {   // live monitor (bit6)
            uint32_t v;
            uputs("t="); uputhex32(t);
            uputs(" rx="); uputhex32(opRx.status);
            uputs(" e1="); uputhex32(*(uint32_t *)(iqEntry1 + 4));
            uputs(" idx="); uputhex32(((rfc_dataEntryPartial_t *)iqEntry1)->nextIndex);
            uputs(" d0="); uputhex32(*(uint32_t *)(iqEntry1 + 12));
            rfreg_read_imm(0x5058, &v); uputs(" API="); uputhex32(v);
            rfreg_read_imm(0x506C, &v); uputs(" STA="); uputhex32(v);
            rfreg_read_imm(0x5084, &v); uputs(" FSTA="); uputhex32(v);
            uputs(" HWIFG="); uputhex32(HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFHWIFG));
            uputs(" HWIEN="); uputhex32(HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFHWIEN));
            uputs(" CPEIFG="); uputhex32(HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIFG));
            uputs("\n");
        }
        CPUdelay(1600);                      // ~100 us
    }
    rf_submit(CMDR_DIR_CMD(CMD_ABORT));
    CPUdelay(16000);

    iq_done = true;
    uputs("entry1 status="); uputhex32(((rfc_dataEntryPartial_t *)iqEntry1)->status);
    uputs(" nextIndex="); uputhex32(((rfc_dataEntryPartial_t *)iqEntry1)->nextIndex);
    uputs(" entry2 status="); uputhex32(((rfc_dataEntryPartial_t *)iqEntry2)->status);
    uputs(" rx.status="); uputhex32(opRx.status);
    uputs("\nrxstats ok="); uputhex32(iqRxStats.nRxOk);
    uputs(" nok="); uputhex32(iqRxStats.nRxNok);
    uputs(" ign="); uputhex32(iqRxStats.nRxIgnored);
    uputs(" stop="); uputhex32(iqRxStats.nRxStopped);
    uputs(" buffull="); uputhex32(iqRxStats.nRxBufFull);
    uputs(" rssi="); uputhex32((uint8_t)iqRxStats.lastRssi);
    uputs("\nIQ data ready in iqEntry1 (dump over JTAG)\n");
}

// ============================================================
// FM TX experiment: 2-GFSK as a 1-bit DAC. The M4 runs a 2nd-order
// sigma-delta modulator on a test tone; each bit selects +dev or -dev, so the
// mean carrier frequency follows the audio. Endless CMD_PROP_TX_ADV
// (pktLen 0) fed from a 4-entry ring of general TX entries.
// ============================================================
#define TX_BYTES 256                       // 2048 bits = 20.48 ms at 100 kbps
#define TX_ENT   (8 + TX_BYTES)
static uint8_t txRing[4][TX_ENT] __attribute__((aligned(4)));
static dataQueue_t txQueue;
static rfc_CMD_PROP_TX_ADV_t opTxAdv;
static float sd_i1, sd_i2, sd_y, osc_c, osc_s, osc_kc, osc_ks, sd_amp;
// Streamed audio (fmtxs): int16 FIFO filled from UART frames, 25 kHz.
#define AF_N     8192                      // samples (power of 2)
#define AF_BLK   512                       // samples per UART frame / credit
static int16_t afifo[AF_N];
static volatile uint32_t af_head, af_tail; // head = write, tail = read
static bool ftx_stream;
static float af_prev, af_cur; static int af_ph; // 4x linear interpolation state
static uint32_t af_under, af_consumed;
static inline float next_audio(void) {
    if (af_ph == 0) {
        af_prev = af_cur;
        if (af_head != af_tail) { af_cur = (float)afifo[af_tail & (AF_N - 1)] * (1.0f / 32768.0f); af_tail++; af_consumed++; }
        else { af_cur = 0.0f; af_under++; }
    }
    float x = af_prev + (af_cur - af_prev) * (float)(af_ph + 1) * 0.25f;
    af_ph = (af_ph + 1) & 3;
    return x;
}
static void sd_fill(uint8_t *d, int nbytes) {
    for (int b = 0; b < nbytes; b++) {
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) {
            float x;
            if (ftx_stream) {
                x = sd_amp * next_audio();
                if (x > 0.7f) x = 0.7f;               // keep the 2nd-order loop stable
                if (x < -0.7f) x = -0.7f;
            } else {
                float c = osc_c * osc_kc - osc_s * osc_ks;   // rotate test tone
                osc_s = osc_s * osc_kc + osc_c * osc_ks; osc_c = c;
                x = sd_amp * osc_s;
            }
            sd_i1 += x - sd_y;
            sd_i2 += sd_i1 - sd_y;
            sd_y = (sd_i2 >= 0.0f) ? 1.0f : -1.0f;
            v = (uint8_t)((v << 1) | (sd_y > 0.0f));      // MSB first
        }
        d[b] = v;
        if (!ftx_stream) {
            float g = 1.5f - 0.5f * (osc_c * osc_c + osc_s * osc_s);  // keep |osc| = 1
            osc_c *= g; osc_s *= g;
        }
    }
}
// UART frame parser for fmtxs: A5 5A + AF_BLK x int16 LE = audio, A5 5B = stop.
static int up_state; static uint32_t up_n; static uint8_t up_lo;
static uint32_t up_frames, up_drop;
static bool uart_audio_poll(void) {             // returns true on stop frame
    while (UARTCharsAvail(UART0_BASE)) {
        uint8_t c = (uint8_t)UARTCharGetNonBlocking(UART0_BASE);
        switch (up_state) {
        case 0: if (c == 0xA5) up_state = 1; break;
        case 1:
            if (c == 0x5A) { up_state = 2; up_n = 0; }
            else if (c == 0x5B) { up_state = 0; return true; }
            else up_state = (c == 0xA5) ? 1 : 0;
            break;
        default:
            if (up_n & 1) {
                if (af_head - af_tail < AF_N) { afifo[af_head & (AF_N - 1)] = (int16_t)(up_lo | (c << 8)); af_head++; }
                else up_drop++;
            } else up_lo = c;
            if (++up_n == 2 * AF_BLK) { up_state = 0; up_frames++; }
        }
    }
    return false;
}
// fmtx [kHz [toneHz [devCode [seconds [txPower]]]]] (decimal except txPower hex)
static uint32_t ftx_khz = 433920, ftx_tone = 1000, ftx_dev = 20, ftx_secs = 3, ftx_pwr = 0x9413;
__attribute__((noinline)) void do_fmtx(void) {
    uint16_t s;
    const float BITRATE = 100000.0f;
    // same clean RF-core bring-up as do_iq (no MCE/RFE patch: stock modem)
    PRCMPowerDomainOff(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_OFF) {}
    PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE);
    while (PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_ON) {}
    HWREG(RFC_PWR_NONBUF_BASE + RFC_PWR_O_PWMCLKEN) =
        RFC_PWR_PWMCLKEN_CPERAM | RFC_PWR_PWMCLKEN_CPE | RFC_PWR_PWMCLKEN_RFC;
    CPUdelay(1600);
    cleanPropPatch();
    rf_patch_cpe_prop();
    use_xosc_hf();
    if (!mode_set) { HWREG(PRCM_BASE + PRCM_O_RFCMODESEL) = RF_MODE_PROPRIETARY_2_4; mode_set = true; }
    HWREG(AON_RTC_BASE + AON_RTC_O_CTL) |= AON_RTC_CTL_EN | AON_RTC_CTL_RTC_UPD_EN;
    (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC); (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
    uputs("BUS_REQUEST: "); print_sta(rf_submit_to(CMDR_DIR_CMD_1BYTE(CMD_BUS_REQUEST, 1), 50000)); uputs("\n");

    memset(&opSetup, 0, sizeof opSetup);
    opSetup.commandNo = CMD_PROP_RADIO_DIV_SETUP;
    opSetup.condition.rule = COND_NEVER;
    opSetup.modulation.modType = 1;                 // 2-GFSK
    opSetup.modulation.deviation = (uint16_t)ftx_dev;   // 250 Hz units
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = 0x10000;          // 100 kbps
    opSetup.rxBw = 0x52;
    opSetup.preamConf.nPreamBytes = 1;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.formatConf.bMsbFirst = 1;
    opSetup.config.biasMode = 1;
    opSetup.txPower = (uint16_t)ftx_pwr;
    opSetup.centerFreq = (uint16_t)(ftx_khz / 1000);
    opSetup.intFreq = 0x8000;
    opSetup.loDivider = ftx_khz >= 861000 ? 5 : ftx_khz >= 287000 ? 10 : 30;
    opSetup.pRegOverride = pOverrides;
    s = rf_run_op((rfc_radioOp_t *)&opSetup, 20000);
    uputs("FMTX SETUP: "); uputs(op_status_name(s)); uputs(" ("); uputhex32(s); uputs(")\n");
    if (op_is_error(s)) return;
    static rfc_CMD_SYNC_START_RAT_t opRat;
    memset(&opRat, 0, sizeof opRat);
    opRat.commandNo = CMD_SYNC_START_RAT;
    opRat.startTrigger.triggerType = TRIG_NOW;
    opRat.condition.rule = COND_NEVER;
    s = rf_run_op((rfc_radioOp_t *)&opRat, 20000);
    uputs("SYNC_START_RAT: "); uputs(op_status_name(s)); uputs("\n");
    memset(&opFs, 0, sizeof opFs);
    opFs.commandNo = CMD_FS;
    opFs.condition.rule = COND_NEVER;
    opFs.frequency = (uint16_t)(ftx_khz / 1000);
    opFs.fractFreq = (uint16_t)(((ftx_khz % 1000) * 65536UL) / 1000);
    s = rf_run_op((rfc_radioOp_t *)&opFs, 20000);
    uputs("FMTX FS: "); uputs(op_status_name(s)); uputs(" ("); uputhex32(s); uputs(")\n");
    if (op_is_error(s)) return;

    // tone oscillator + sigma-delta state
    float w = 6.2831853f * (float)ftx_tone / BITRATE;
    float w2 = w * w;                                 // Taylor (w < 0.4 rad, no libm)
    osc_kc = 1.0f - w2 / 2 + w2 * w2 / 24 - w2 * w2 * w2 / 720;
    osc_ks = w * (1.0f - w2 / 6 + w2 * w2 / 120 - w2 * w2 * w2 / 5040);
    osc_c = 1.0f; osc_s = 0.0f;
    sd_i1 = sd_i2 = 0.0f; sd_y = 1.0f;
    sd_amp = ftx_stream ? 1.0f : 0.6f;               // tone: 0.6 x dev peak
    uint32_t credits_sent = 0;
    if (ftx_stream) {
        UARTFIFOEnable(UART0_BASE);
        af_head = af_tail = 0; af_prev = af_cur = 0.0f; af_ph = 0;
        af_under = af_consumed = 0; up_state = 0; up_frames = up_drop = 0;
        while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
        uputs("FMTXREADY\n");
        for (int k = 0; k < AF_N / AF_BLK - 2; k++) { UARTCharPut(UART0_BASE, 'C'); credits_sent++; }
        // pre-buffer half the FIFO (or give up after ~3 s)
        for (uint32_t t = 0; af_head - af_tail < AF_N / 2 && t < 3000000; t++) {
            if (uart_audio_poll()) break;
        }
    }
    for (int i = 0; i < 4; i++) {
        rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)txRing[i];
        e->pNextEntry = txRing[(i + 1) & 3];
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_GEN;
        e->config.lenSz = 0;
        e->config.irqIntv = 0;
        e->length = TX_BYTES;
        sd_fill(&e->data, TX_BYTES);
        if (ftx_stream) uart_audio_poll();
    }
    txQueue.pCurrEntry = txRing[0];
    txQueue.pLastEntry = 0;

    memset(&opTxAdv, 0, sizeof opTxAdv);
    opTxAdv.commandNo = CMD_PROP_TX_ADV;
    opTxAdv.condition.rule = COND_NEVER;
    opTxAdv.startTrigger.triggerType = TRIG_NOW;
    opTxAdv.preTrigger.triggerType = TRIG_NOW;
    opTxAdv.numHdrBits = 0;
    opTxAdv.pktLen = 0;                              // unlimited: data from queue
    opTxAdv.syncWord = 0x930B51DE;
    opTxAdv.pPkt = (uint8_t *)&txQueue;
    opTxAdv.status = IDLE;
    if (!ftx_stream) while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
    rf_submit((uint32_t)&opTxAdv);

    // Refill FINISHED entries in 16-byte chunks so the UART RX FIFO is drained
    // often enough (a full 256-byte refill takes ~1 ms = ~90 UART bytes).
    uint32_t need = ftx_stream ? 0xFFFFFFFF : (uint32_t)(ftx_secs * BITRATE / (TX_BYTES * 8));
    uint32_t got = 0, idle = 0, fill_off = 0;
    volatile rfc_dataEntryGeneral_t *cur = (volatile rfc_dataEntryGeneral_t *)txRing[0];
    while (got < need) {
        if (ftx_stream) {
            uint32_t h0 = af_head;
            if (uart_audio_poll()) break;
            idle = (af_head != h0 || af_head != af_tail) ? 0 : idle + 1;
            if (idle > 2000000) break;                       // no audio for a while
            while (credits_sent * AF_BLK < af_consumed + AF_N - 2 * AF_BLK) {
                UARTCharPut(UART0_BASE, 'C'); credits_sent++;
            }
        } else {
            if (UARTCharsAvail(UART0_BASE)) break;
            if (++idle > 100000000) break;                 // safety only; need bounds it
        }
        if (*(volatile uint16_t *)&opTxAdv.status & 0x0C00) break;   // op ended
        if (cur->status == DATA_ENTRY_FINISHED) {
            sd_fill((uint8_t *)&cur->data + fill_off, 16);
            fill_off += 16;
            if (fill_off == TX_BYTES) {
                fill_off = 0;
                cur->status = DATA_ENTRY_PENDING;
                got++;
                cur = (volatile rfc_dataEntryGeneral_t *)cur->pNextEntry;
            }
        }
    }
    uint16_t st_run = opTxAdv.status;
    rf_submit(CMDR_DIR_CMD(CMD_ABORT));
    CPUdelay(16000);
    if (ftx_stream) {
        CPUdelay(160000);                                    // let the PC stop sending
        while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
        uputs("\nFMTXSTOP frames="); uputhex32(up_frames);
        uputs(" drop="); uputhex32(up_drop);
        uputs(" underrun="); uputhex32(af_under);
        uputs(" consumed="); uputhex32(af_consumed); uputs("\n");
    }
    uputs("fmtx: refilled="); uputhex32(got); uputs(" of "); uputhex32(need);
    uputs(" status during="); uputhex32(st_run);
    uputs(" after abort="); uputhex32(opTxAdv.status); uputs("\n");
}

// rf_submit with a timeout (immediate commands to invalid addresses never ack).
static uint32_t rf_submit_to(uint32_t raw_cmd, uint32_t spins) {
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

// Read an RF-core hardware register (offset from 0x40040000) via the
// CMD_READ_RFREG immediate command (0x0601) - result in CMDSTA.
// GDB-callable; returns the raw CMDSTA (register value in low bits).
__attribute__((noinline)) uint32_t rfreg_read(uint16_t addr) {
    return rf_submit_to(CMDR_DIR_CMD_2BYTE(0x0601, addr), 50000);
}

// Same command in the form the SDK documents (rf_common_cmd.h):
// immediate command, struct {commandNo, address, value}, value written back.
static rfc_CMD_READ_RFREG_t g_rdreg __attribute__((aligned(4)));
__attribute__((noinline)) uint32_t rfreg_read_imm(uint16_t addr, uint32_t *val) {
    g_rdreg.commandNo = CMD_READ_RFREG;
    g_rdreg.address = addr;
    g_rdreg.value = 0xA5A5A5A5;              // sentinel: unchanged = not written
    uint32_t sta = rf_submit_to((uint32_t)&g_rdreg, 50000);
    *val = g_rdreg.value;
    return sta;
}

// rr <offset>: read RF-core register offset (from 0x40040000) both ways.
// Offsets < 0x4000 (RFC_PWR/DBELL/RAT) are also ARM-readable: control test.
static void do_rfreg(const char *p) {
    uint32_t off, val;
    if (!parse_hex32(&p, &off) || off > 0xFFFC) { uputs("usage: rr <hexoff>\n"); return; }
    if (off < 0x4000) {
        uputs("ARM    : "); uputhex32(HWREG(0x40040000 + off)); uputs("\n");
    }
    uputs("imm    : "); print_sta(rfreg_read_imm((uint16_t)off, &val));
    uputs(" value="); uputhex32(val); uputs("\n");
    uputs("direct : "); print_sta(rfreg_read((uint16_t)off)); uputs("\n");
}

// ============================================================
// Boot self-tests
// ============================================================
static bool run_tests(void) {
    bool pass = true;
    uint32_t sta, val;

    uputs("[1] CPE patch image at 0x2100404C:\n");
    uint32_t resident = *(volatile uint32_t *)0x2100404C;
    uputs("    readback = "); uputhex32(resident);
    if (resident == patchImageCpe[0]) {
        uputs("  (custom CMD7 patch resident)\n");
    } else {
        uputs("  (other patch resident - CMD7 tests skipped, use 'p')\n");
        return false;
    }

    // echo returns (arg << 8) | CMDSTA_Done
    sta = cmd_echo(0xBEEF);
    uputs("[2] CMD7_ECHO_TEST: "); print_sta(sta); uputs("\n");
    if (sta != ((0xBEEFUL << 8) | CMDSTA_DONE)) pass = false;

    g_scratch = 0;
    sta = cmd_mem_write((uint32_t)&g_scratch, 32, 0xC0DEC0DE);
    uputs("[3] CMD7_MEM_WRITE -> ARM SRAM: "); print_sta(sta);
    uputs(", scratch now "); uputhex32(g_scratch); uputs("\n");
    if (cmdsta_code(sta) != CMDSTA_DONE || g_scratch != 0xC0DEC0DE) pass = false;

    sta = cmd_mem_read((uint32_t)&g_scratch, 32, &val);
    uputs("[4] CMD7_MEM_READ  <- ARM SRAM: "); print_sta(sta);
    uputs(", value_out "); uputhex32(val); uputs("\n");
    if (cmdsta_code(sta) != CMDSTA_DONE || val != 0xC0DEC0DE) pass = false;

    sta = cmd_mem_read(0x2100404C, 32, &val);
    uputs("[5] CMD7_MEM_READ  <- 0x2100404C: "); print_sta(sta);
    uputs(", value_out "); uputhex32(val); uputs("\n");
    if (cmdsta_code(sta) != CMDSTA_DONE || val != patchImageCpe[0]) pass = false;

    if (pass) {
        uputs("ALL TESTS PASSED - custom code is running on the CPE (radio core)\n");
        GPIO_writeDio(PIN_LED_RED, 1);
    } else {
        uputs("TESTS FAILED (see above)\n");
    }
    return pass;
}

// ============================================================
// Interactive console
// ============================================================
static void print_help(void) {
    uputs(
    "commands (all args hex):\n"
    "  e <arg16>                 echo test; arg returns in CMDSTA bits 8..23\n"
    "  r8|r16|r32 <addr>         read through the radio core\n"
    "  w8|w16|w32 <addr> <val>   write through the radio core\n"
    "  dump <addr> <len>         dump up to F0 bytes through the radio core\n"
    "  fill <addr> <len> <byte>  fill memory through the radio core\n"
    "  d <cmd32>                 submit raw doorbell command (TI direct cmds)\n"
    "  rr <off>                  CMD_READ_RFREG at 0x40040000+off (both forms)\n"
    "  cw [freqMHz]              start carrier (default 1B1 = 433.92 MHz)\n"
    "  iq [skipmask]             capture raw I/Q (bit0 no MCE_RFE ovr, bit1 no MCE patch, bit2 no ovr)\n"
    "  fm [kHz [div]]            live NBFM audio stream, decimal kHz (default 433920; div forces loDivider)\n"
    "  fmtx [kHz [Hz [dev [s [pwr]]]]] FM test-tone TX (dec; dev in 250 Hz, pwr raw hex, def 9413)\n"
    "  fmtxs [kHz [Hz [dev [s [pwr]]]]] FM TX of audio streamed over UART (use fmtx.py)\n"
    "  ab                        abort op + synth powerdown\n"
    "  p                         swap in custom CMD7 patch (radio ops off)\n"
    "  t                         rerun boot self-tests\n"
    "  x                         force CPE crash (needs board reset after!)\n"
    "  h                         this help\n");
}

static void do_read(const char *p, uint8_t width) {
    uint32_t addr, val;
    if (!parse_hex32(&p, &addr)) { uputs("usage: rXX <hexaddr>\n"); return; }
    uint32_t sta = cmd_mem_read(addr, width, &val);
    print_sta(sta);
    uputs("  value="); uputhex32(val); uputs("\n");
}

static void do_write(const char *p, uint8_t width) {
    uint32_t addr, val;
    if (!parse_hex32(&p, &addr) || !parse_hex32(&p, &val)) {
        uputs("usage: wXX <hexaddr> <hexval>\n"); return;
    }
    print_sta(cmd_mem_write(addr, width, val));
    uputs("\n");
}

static void do_dump(const char *p) {
    uint32_t addr, len;
    if (!parse_hex32(&p, &addr) || !parse_hex32(&p, &len) || !len || len > MAX_ARRAY) {
        uputs("usage: dump <hexaddr> <hexlen, 1..F0>\n"); return;
    }
    uint32_t sta = cmd_array_read(addr, (uint16_t)len);
    if (cmdsta_code(sta) != CMDSTA_DONE) { print_sta(sta); uputs("\n"); return; }
    for (uint32_t i = 0; i < len; i += 16) {
        uputhex32(addr + i); uputc(':'); uputc(' ');
        for (uint32_t j = 0; j < 16 && i + j < len; j++) {
            uputc_hex8(g_blk[8 + i + j]);
            uputc(' ');
        }
        uputs(" |");
        for (uint32_t j = 0; j < 16 && i + j < len; j++) {
            char c = (char)g_blk[8 + i + j];
            uputc((c >= ' ' && c <= '~') ? c : '.');
        }
        uputs("|\n");
    }
}

static void console(void) {
    static char line[64];

    for (;;) {
        uputs("radio> ");
        ugets(line, sizeof(line));
        const char *p = line;
        uint32_t a, b;

        if      (kw(&p, "h") || kw(&p, "?")) print_help();
        else if (kw(&p, "e")) {
            if (!parse_hex32(&p, &a)) uputs("usage: e <hexarg16>\n");
            else { print_sta(cmd_echo((uint16_t)a)); uputs("\n"); }
        }
        else if (kw(&p, "rr"))  do_rfreg(p);
        else if (kw(&p, "r8"))  do_read(p, 8);
        else if (kw(&p, "r16")) do_read(p, 16);
        else if (kw(&p, "r32") || kw(&p, "r")) do_read(p, 32);
        else if (kw(&p, "w8"))  do_write(p, 8);
        else if (kw(&p, "w16")) do_write(p, 16);
        else if (kw(&p, "w32") || kw(&p, "w")) do_write(p, 32);
        else if (kw(&p, "dump")) do_dump(p);
        else if (kw(&p, "fill")) {
            uint32_t cnt;
            if (!parse_hex32(&p, &a) || !parse_hex32(&p, &cnt) || !parse_hex32(&p, &b) ||
                !cnt || cnt > MAX_ARRAY) {
                uputs("usage: fill <hexaddr> <hexlen 1..F0> <hexbyte>\n");
            } else {
                print_sta(cmd_array_fill(a, (uint8_t)b, (uint16_t)cnt));
                uputs("\n");
            }
        }
        else if (kw(&p, "d")) {
            if (!parse_hex32(&p, &a)) uputs("usage: d <hexcmd32>\n");
            else { print_sta(rf_submit(a)); uputs("\n"); }
        }
        else if (kw(&p, "cw")) do_carrier(p);
        else if (kw(&p, "fm")) {                // fm [kHz decimal]: live NBFM audio stream
            uint32_t khz = 0;
            const char *q = p;
            while (*q == ' ') q++;
            while (*q >= '0' && *q <= '9') khz = khz * 10 + (uint32_t)(*q++ - '0');
            iq_freq_khz = khz;
            uint32_t dv = 0;
            while (*q == ' ') q++;
            while (*q >= '0' && *q <= '9') dv = dv * 10 + (uint32_t)(*q++ - '0');
            iq_lodiv = dv;
            do_iq(0x7320);
        }
        else if (kw(&p, "fmtx") || (kw(&p, "fmtxs") && (ftx_stream = true))) {              // fmtx [kHz [toneHz [devCode [secs [pwrHex]]]]]
            uint32_t v[4] = { ftx_khz, ftx_tone, ftx_dev, ftx_secs };
            const char *q = p;
            for (int i = 0; i < 4; i++) {
                while (*q == ' ') q++;
                if (*q < '0' || *q > '9') break;
                v[i] = 0;
                while (*q >= '0' && *q <= '9') v[i] = v[i] * 10 + (uint32_t)(*q++ - '0');
            }
            ftx_khz = v[0]; ftx_tone = v[1]; ftx_dev = v[2]; ftx_secs = v[3];
            parse_hex32(&q, &ftx_pwr);
            do_fmtx();
            ftx_stream = false;
        }
        else if (kw(&p, "iq")) { uint32_t m = 0; parse_hex32(&p, &m); do_iq(m); }
        else if (kw(&p, "ab")) do_abort();
        else if (kw(&p, "p")) {
            rf_patch_cpe_custom();
            uputs("custom CMD7 patch loaded (radio prop ops disabled until next 'cw')\n");
        }
        else if (kw(&p, "t")) run_tests();
        else if (kw(&p, "x")) {
            uputs("forcing CPE crash... radio core will die until reset\n");
            print_sta(cmd_force_crash()); uputs("\n");
        }
        else uputs("unknown command (h for help)\n");
    }
}

int main(void) {
    // Enable the FPU (CP10/CP11 full access) - the build is hard-float and the
    // on-M4 FM demodulator uses it; without this the first VFP op faults.
    HWREG(0xE000ED88) |= (0xFUL << 20);              // SCB->CPACR
    __asm volatile ("dsb\n isb");
    SetupTrimDevice();
    uart_init();
    led_init();

    uputs("\n=== CPE patch test (");
#ifdef CATSNIFFER
    uputs("CatSniffer v3");
#else
    uputs("LP-CC1352P7-4");
#endif
    uputs(") ===\n");

    rf_power_on();
    // Only ONE CPE patch can be resident (they share the same CPERAM image
    // area at 0x2100404C and table at 0x210003D4). Boot with TI's prop patch
    // (radio-capable); 'p' swaps in our CMD7 patch, 'cw' restores the prop
    // patch before driving the radio.
    rf_patch_cpe_prop();
    uputs("CPE: TI prop patch loaded (radio mode; 'p' swaps to CMD7 patch)\n");

    run_tests();
    print_help();
    console();   // never returns
}
