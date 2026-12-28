// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// fm_rx: narrowband FM receiver for the CatSniffer v3 (CC1352P7).
//
// Signal path: TI's MCE IQ-dump patch (SWRA571B, IQFifoBlind) pushes 12-bit
// I/Q at 50 kSps into the modem FIFO; an endless CMD_PROP_RX moves it into a
// 4-entry ring of partial entries in system SRAM; the M4 demodulates each
// entry (polar discriminator) and streams 25 kHz int16 audio over the UART.
//
// Console (921600 8N1):
//   fm [kHz]   stream audio: "FMSTREAM 25000 S16LE\n" then frames
//              A5 5A seqLo seqHi + 512 x int16 LE; any received byte stops it
//   iq [kHz]   one-shot raw I/Q capture (30 entries, 0.61 s) into iqBig for a
//              JTAG dump (3 bytes per pair, see tools/fmdemod.py)
//   h          help
// Host side: fmrx.py (live audio / WAV).
#include <stdint.h>
#include <stdbool.h>

#include "board.h"
#include "console.h"
#include "rfcore.h"

#include "hw_types.h"
#include "hw_memmap.h"
#include "setup.h"
#include "cpu.h"
#include "uart.h"

#define IQ_PAIRS 1024                        // per entry: 20.48 ms at 50 kSps
#define IQ_HDR   12                          // partial entry header
#define IQ_ENT   (IQ_HDR + IQ_PAIRS * 3)
#define IQ_NBIG  30

static uint32_t pOverridesIq[] = {
    MCE_RFE_OVERRIDE(1, 0, 2, 0, 4, 0),      // MCE runs the IQ-dump patch in IQFifoBlind mode
    (uint32_t)0x00F788D3,                    // DCDC
    (uint32_t)0x4001405D,                    // ANADIV sub-1G
    (uint32_t)0x08141131,                    // ANADIV
    ADI_2HALFREG_OVERRIDE(0, 16, 0x8, 0x8, 17, 0x1, 0x1),  // PA ramp
    HW_REG_OVERRIDE(0x609C, 0x001A),         // AGC reference level
    (uint32_t)0x000188A3,                    // RSSI offset
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),   // IF amp
    HW_REG_OVERRIDE(0x6028, 0x001A),         // PA ramp-down
    (uint32_t)0x001082C3,                    // avoid internal FIFO overflow
    ADI_REG_OVERRIDE(0, 12, 0xF8),           // PA trim
    HW_REG_OVERRIDE(0x5328, 0x070C),         // real I/Q (0x070D = test pattern)
    (uint32_t)0xFFFFFFFF
};

static uint8_t ring[4][IQ_ENT] __attribute__((aligned(4)));
uint8_t iqBig[IQ_NBIG * IQ_ENT] __attribute__((aligned(4)));   // JTAG dump target
volatile uint32_t iq_big_n;
static dataQueue_t rxQueue;
static rfc_CMD_PROP_RX_t opRx;
static rfc_propRxOutput_t rxStats;
static rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t opSetup;

// ---- NBFM demodulator ----
static float fast_atan2f(float y, float x) {  // max error ~0.0015 rad
    const float PI = 3.14159265f, PI_2 = 1.57079633f;
    float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float a = (ax > ay) ? ay / ax : ax / ay, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = PI_2 - r;
    if (x < 0) r = PI - r;
    if (y < 0) r = -r;
    return r;
}
static float fm_pi, fm_pq, fm_dc, fm_acc;
static int fm_half;
static inline int s12(int v) { return (v & 0x800) ? v - 4096 : v; }
// One entry of I/Q (3 bytes per pair) -> pairs/2 audio samples at 25 kHz.
static int fm_demod_block(const uint8_t *d, int pairs, int16_t *out) {
    int n = 0;
    for (int k = 0; k < pairs; k++, d += 3) {
        float i = (float)s12(d[0] | ((d[1] & 0xF) << 8));
        float q = (float)s12((d[1] >> 4) | (d[2] << 4));
        float re = i * fm_pi + q * fm_pq;      // x[n] * conj(x[n-1])
        float im = q * fm_pi - i * fm_pq;
        fm_pi = i; fm_pq = q;
        float ang = fast_atan2f(im, re);       // rad/sample
        fm_dc += 0.0005f * (ang - fm_dc);      // track carrier offset
        fm_acc += ang - fm_dc;
        if (++fm_half == 2) {                  // 50 -> 25 kHz
            float v = fm_acc * 0.5f * 10430.4f * 4.0f;
            if (v > 32767.0f) v = 32767.0f;
            if (v < -32768.0f) v = -32768.0f;
            out[n++] = (int16_t)v;
            fm_acc = 0.0f; fm_half = 0;
        }
    }
    return n;
}

static void build_queue(uint8_t *base, int n, int stride) {
    for (int i = 0; i < n; i++) {
        rfc_dataEntryPartial_t *e = (rfc_dataEntryPartial_t *)(base + i * stride);
        memset(e, 0, IQ_HDR);
        e->pNextEntry = base + ((i + 1) % n) * stride;
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_PARTIAL;
        e->length = IQ_PAIRS * 3 + 4;          // data + pktStatus/nextIndex
    }
    rxQueue.pCurrEntry = base;
    rxQueue.pLastEntry = 0;
}

// Boot the RF core with the IQ-dump patch, tune, start the endless RX.
static bool rx_start(uint32_t khz, uint8_t *base, int n, int stride) {
    rf_core_start(true);
    memset(&opSetup, 0, sizeof opSetup);
    opSetup.modulation.modType = 1;
    opSetup.modulation.deviation = 0x19;
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = 0x2000;      // 12.5 kbps -> 50 kSps I/Q
    opSetup.rxBw = 0x4D;                       // 38.9 kHz
    opSetup.preamConf.nPreamBytes = 4;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.config.biasMode = 1;
    opSetup.txPower = 0x9413;
    opSetup.intFreq = 0x8000;
    opSetup.pRegOverride = pOverridesIq;
    build_queue(base, n, stride);
    if (op_is_error(rf_tune(&opSetup, khz))) return false;

    memset(&opRx, 0, sizeof opRx);
    opRx.commandNo = CMD_PROP_RX;
    opRx.condition.rule = COND_NEVER;
    opRx.pktConf.bRepeatOk = 1;
    opRx.pktConf.bVarLen = 1;
    opRx.rxConf.bIncludeHdr = 1;
    opRx.syncWord = 0x930B51DE;
    opRx.maxPktLen = 0;                        // unlimited: the I/Q is one endless packet
    opRx.endTrigger.triggerType = TRIG_NEVER;
    opRx.pQueue = &rxQueue;
    memset(&rxStats, 0, sizeof rxStats);
    opRx.pOutput = (uint8_t *)&rxStats;
    // Never rf_run_op() here: it would wait while nobody recycles the ring.
    rf_start_op((rfc_radioOp_t *)&opRx);
    return true;
}

static void do_fm(uint32_t khz) {
    static int16_t blk[IQ_PAIRS / 2];
    if (!rx_start(khz, &ring[0][0], 4, IQ_ENT)) return;
    fm_pi = fm_pq = fm_dc = fm_acc = 0.0f; fm_half = 0;
    while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
    uputs("FMSTREAM 25000 S16LE\n");
    volatile rfc_dataEntryPartial_t *cur = (volatile rfc_dataEntryPartial_t *)ring[0];
    uint16_t seq = 0;
    for (;;) {
        if (UARTCharsAvail(UART0_BASE)) break;
        if (*(volatile uint16_t *)&opRx.status & 0x0C00) break;   // RX ended
        if (cur->status != DATA_ENTRY_FINISHED) continue;
        int n = fm_demod_block((const uint8_t *)&cur->rxData, IQ_PAIRS, blk);
        cur->nextIndex = 0;                    // recycle (SWRA571 scheme)
        ((volatile uint8_t *)cur)[8] = 0;      // pktStatus (offset 8, 16 bit)
        ((volatile uint8_t *)cur)[9] = 0;
        cur->status = DATA_ENTRY_PENDING;
        cur = (volatile rfc_dataEntryPartial_t *)cur->pNextEntry;
        const uint8_t *b = (const uint8_t *)blk;
        UARTCharPut(UART0_BASE, 0xA5); UARTCharPut(UART0_BASE, 0x5A);
        UARTCharPut(UART0_BASE, seq & 0xFF); UARTCharPut(UART0_BASE, seq >> 8);
        for (int k = 0; k < 2 * n; k++) UARTCharPut(UART0_BASE, b[k]);
        seq++;
    }
    uint16_t st = opRx.status;
    rf_abort();
    for (int z = 0; z < 8; z++) UARTCharPut(UART0_BASE, 0);
    uputs("\nFMSTOP frames="); uputdec(seq);
    uputs(" rx.status="); uputhex32(st);
    uputs(" buffull="); uputdec(rxStats.nRxBufFull); uputs("\n");
}

static void do_iq(uint32_t khz) {
    memset(iqBig, 0, sizeof iqBig);
    if (!rx_start(khz, iqBig, IQ_NBIG, IQ_ENT)) return;
    rfc_dataEntryPartial_t *last = (rfc_dataEntryPartial_t *)&iqBig[(IQ_NBIG - 1) * IQ_ENT];
    for (uint32_t t = 0; t < 20000; t++) {     // up to ~2 s
        uint8_t st = *(volatile uint8_t *)&last->status;
        if (st == DATA_ENTRY_FINISHED || st == DATA_ENTRY_UNFINISHED) break;
        CPUdelay(1600);
    }
    rf_abort();
    uint32_t fin = 0;
    for (int i = 0; i < IQ_NBIG; i++)
        if (((rfc_dataEntryPartial_t *)&iqBig[i * IQ_ENT])->status == DATA_ENTRY_FINISHED) fin++;
    iq_big_n = fin;
    uputs("iq: entries="); uputdec(fin);
    uputs(" at "); uputhex32((uint32_t)iqBig);
    uputs(" stride "); uputdec(IQ_ENT); uputs(" (dump over JTAG)\n");
}

static void help(void) {
    uputs("fm_rx commands (kHz decimal, default 433920):\n"
          "  fm [kHz]   live NBFM audio stream (use fmrx.py); any byte stops it\n"
          "  iq [kHz]   one-shot I/Q capture into iqBig for a JTAG dump\n"
          "  h          help\n");
}

int main(void) {
    fpu_enable();                              // hard-float build: before any VFP op
    SetupTrimDevice();
    uart_init();
    led_init();
    led_set(true);
    uputs("\n=== fm_rx (CatSniffer v3) ===\n");
    help();
    static char line[48];
    for (;;) {
        uputs("fm_rx> ");
        ugets(line, sizeof line);
        const char *p = line;
        uint32_t khz = 433920;
        if (kw(&p, "fm"))      { parse_dec(&p, &khz); do_fm(khz); }
        else if (kw(&p, "iq")) { parse_dec(&p, &khz); do_iq(khz); }
        else if (kw(&p, "h") || kw(&p, "?")) help();
        else if (*p) uputs("unknown command (h for help)\n");
    }
}
