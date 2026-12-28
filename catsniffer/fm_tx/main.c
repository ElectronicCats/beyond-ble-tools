// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// fm_tx: narrowband FM transmitter for the CatSniffer v3 (CC1352P7), using
// only stock radio commands.
//
// The 2-GFSK modulator (100 kbps) is used as a 1-bit DAC: the M4 runs a
// 2nd-order sigma-delta modulator on the audio, each bit selects +dev or
// -dev, so the mean carrier frequency follows the audio. The bits feed an
// endless CMD_PROP_TX_ADV (pktLen 0) from a 4-entry ring of general TX
// entries that the M4 refills as the CPE marks them FINISHED.
//
// Console (921600 8N1), numbers decimal except pwr (raw PA value, hex):
//   tone [kHz [Hz [dev [s [pwr]]]]]  test tone, default 433920 1000 20 3 9413
//   stream [kHz [dev [pwr]]]          audio from the PC (use fmtx.py):
//       board prints "FMTXREADY", then sends one 'C' credit per 512-sample
//       block it has room for; PC answers each credit with A5 5A + 512 x
//       int16 LE (25 kHz). A5 5B stops.
//   play [kHz [dev [pwr [loop]]]]     transmit the audio clip stored in flash
//       at 0x10000 by fmclip.py (int8, any rate 4-100 kHz); loop=1 repeats
//   sink [a]                          UART receive test (no radio): counts
//       bytes, checks byte[i] = i & 0xFF (or 0x20 + i % 95 with 'a'), reports after 1.5 s idle
//       (use ../tools/bridge_test.py)
//   h                                 help
// dev is in 250 Hz steps (20 = 5 kHz): full-scale audio (0.7 clip) gives
// 0.7 x dev peak deviation, the tone uses 0.6 x dev.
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

#define BITRATE   100000.0f
#define TX_BYTES  256                        // 2048 bits = 20.48 ms
#define TX_ENT    (8 + TX_BYTES)             // general entry header + data
#define CHUNK     16                         // bytes per refill step (~70 us)

static uint32_t pOverridesTx[] = {           // from the SysConfig sub-1G 2-GFSK config
    ADI_2HALFREG_OVERRIDE(0, 16, 0x8, 0x8, 17, 0x1, 0x1),  // PA ramp time
    HW_REG_OVERRIDE(0x609C, 0x001C),         // AGC reference level
    (uint32_t)0x000688A3,
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),   // IF amp
    HW_REG_OVERRIDE(0x6028, 0x001A),         // PA ramp-down
    (uint32_t)0x00F788D3,                    // DCDC
    (uint32_t)0xFFFFFFFF
};

static uint8_t txRing[4][TX_ENT] __attribute__((aligned(4)));
static dataQueue_t txQueue;
static rfc_CMD_PROP_TX_ADV_t opTx;
static rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t opSetup;

// ---- audio sources ----
#define AF_N    8192                         // audio FIFO, samples (power of 2)
#define AF_BLK  512                          // samples per UART frame / credit
static int16_t afifo[AF_N];
static uint32_t af_head, af_tail;            // head = write, tail = read
static uint32_t af_under, af_consumed;
static float af_prev, af_cur;
static int af_ph;                            // 4x linear interpolation 25 kHz -> 100 kHz
static bool streaming;
static float osc_c, osc_s, osc_kc, osc_ks;   // test tone rotator

// Audio clip in flash (written by fmclip.py over JTAG):
//   CLIP_ADDR: u32 magic 'FMCL', u32 sample rate, u32 sample count, u32 0,
//   then int8 samples. Region ends before the last page (CCFG).
#define CLIP_ADDR   0x00010000u
#define CLIP_END    0x000AE000u
#define CLIP_MAGIC  0x4C434D46u              // "FMCL" little endian
static bool clip_on, clip_loop, clip_done;
static const int8_t *clip_p;
static uint32_t clip_n, clip_pos;            // integer sample index
static uint32_t clip_frac, clip_step;        // fraction / step in 1/65536 sample

static inline float next_sample(void) {
    if (clip_on) {
        if (clip_pos + 1 >= clip_n) {
            if (!clip_loop) { clip_done = true; return 0.0f; }
            clip_pos = 0;
        }
        float f = (float)clip_frac * (1.0f / 65536.0f);
        float a = (float)clip_p[clip_pos], b = (float)clip_p[clip_pos + 1];
        clip_frac += clip_step;
        clip_pos += clip_frac >> 16;
        clip_frac &= 0xFFFF;
        float x = (a + (b - a) * f) * (1.0f / 128.0f);
        if (x > 0.7f) x = 0.7f;
        if (x < -0.7f) x = -0.7f;
        return x;
    }
    if (!streaming) {
        float c = osc_c * osc_kc - osc_s * osc_ks;
        osc_s = osc_s * osc_kc + osc_c * osc_ks; osc_c = c;
        return 0.6f * osc_s;
    }
    if (af_ph == 0) {
        af_prev = af_cur;
        if (af_head != af_tail) {
            af_cur = (float)afifo[af_tail & (AF_N - 1)] * (1.0f / 32768.0f);
            af_tail++; af_consumed++;
        } else { af_cur = 0.0f; af_under++; }
    }
    float x = af_prev + (af_cur - af_prev) * (float)(af_ph + 1) * 0.25f;
    af_ph = (af_ph + 1) & 3;
    if (x > 0.7f) x = 0.7f;                  // keep the 2nd-order loop stable
    if (x < -0.7f) x = -0.7f;
    return x;
}

// ---- 2nd-order sigma-delta -> packed bits, MSB first ----
static float sd_i1, sd_i2, sd_y;
static void sd_fill(uint8_t *d, int nbytes) {
    for (int b = 0; b < nbytes; b++) {
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) {
            float x = next_sample();
            sd_i1 += x - sd_y;
            sd_i2 += sd_i1 - sd_y;
            sd_y = (sd_i2 >= 0.0f) ? 1.0f : -1.0f;
            v = (uint8_t)((v << 1) | (sd_y > 0.0f));
        }
        d[b] = v;
        if (!streaming && !clip_on) {        // renormalise the rotator
            float g = 1.5f - 0.5f * (osc_c * osc_c + osc_s * osc_s);
            osc_c *= g; osc_s *= g;
        }
    }
}

// ---- UART frame parser (stream mode) ----
static int up_state;
static uint32_t up_n, up_frames, up_drop;
static uint8_t up_lo;
static bool uart_audio_poll(void) {          // true on stop frame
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

static bool tx_tune(uint32_t khz, uint32_t dev, uint32_t pwr) {
    rf_core_start(false);
    memset(&opSetup, 0, sizeof opSetup);
    opSetup.modulation.modType = 1;          // 2-GFSK
    opSetup.modulation.deviation = (uint16_t)dev;
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = 0x10000;   // 100 kbps
    opSetup.rxBw = 0x52;
    opSetup.preamConf.nPreamBytes = 1;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.formatConf.bMsbFirst = 1;
    opSetup.config.biasMode = 1;
    opSetup.txPower = (uint16_t)pwr;         // raw PA value (0xFFFF = ERROR_PAR)
    opSetup.intFreq = 0x8000;
    opSetup.pRegOverride = pOverridesTx;
    return !op_is_error(rf_tune(&opSetup, khz));
}

// Shared TX loop. seconds = 0 runs until stop frame / audio timeout.
static void run_tx(uint32_t seconds) {
    sd_i1 = sd_i2 = 0.0f; sd_y = 1.0f;
    uint32_t credits = 0;
    if (streaming) {
        af_head = af_tail = 0; af_prev = af_cur = 0.0f; af_ph = 0;
        af_under = af_consumed = 0; up_state = 0; up_frames = up_drop = 0;
        while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
        uputs("FMTXREADY\n");
        for (; credits < AF_N / AF_BLK - 2; credits++) UARTCharPut(UART0_BASE, 'C');
        for (uint32_t t = 0; af_head - af_tail < AF_N / 2 && t < 3000000; t++)   // pre-buffer
            if (uart_audio_poll()) break;
    }
    for (int i = 0; i < 4; i++) {
        rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)txRing[i];
        e->pNextEntry = txRing[(i + 1) & 3];
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_GEN;
        e->config.lenSz = 0;
        e->config.irqIntv = 0;
        e->length = TX_BYTES;
        for (int o = 0; o < TX_BYTES; o += CHUNK) {
            sd_fill(&e->data + o, CHUNK);
            if (streaming) uart_audio_poll();
        }
    }
    txQueue.pCurrEntry = txRing[0];
    txQueue.pLastEntry = 0;

    memset(&opTx, 0, sizeof opTx);
    opTx.commandNo = CMD_PROP_TX_ADV;
    opTx.condition.rule = COND_NEVER;
    opTx.startTrigger.triggerType = TRIG_NOW;
    opTx.preTrigger.triggerType = TRIG_NOW;
    opTx.pktLen = 0;                         // unlimited: data comes from the queue
    opTx.syncWord = 0x930B51DE;
    opTx.pPkt = (uint8_t *)&txQueue;
    if (!streaming) while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
    rf_start_op((rfc_radioOp_t *)&opTx);

    // Refill in CHUNK steps so the UART RX FIFO (32 bytes) is drained often:
    // a whole 256-byte refill takes ~1 ms = ~90 UART bytes at 921600.
    uint32_t need = seconds ? (uint32_t)(seconds * BITRATE / (TX_BYTES * 8)) : 0xFFFFFFFF;
    uint32_t got = 0, idle = 0, off = 0;
    volatile rfc_dataEntryGeneral_t *cur = (volatile rfc_dataEntryGeneral_t *)txRing[0];
    while (got < need) {
        if (streaming) {
            uint32_t h0 = af_head;
            if (uart_audio_poll()) break;
            idle = (af_head != h0 || af_head != af_tail) ? 0 : idle + 1;
            if (idle > 2000000) break;           // audio stopped arriving
            while (credits * AF_BLK < af_consumed + AF_N - 2 * AF_BLK) {
                UARTCharPut(UART0_BASE, 'C'); credits++;
            }
        } else if (console_stop_requested()) break;
        if (clip_done) break;                    // clip played out
        if (*(volatile uint16_t *)&opTx.status & 0x0C00) break;   // op ended (e.g. TXUNF)
        if (cur->status != DATA_ENTRY_FINISHED) continue;
        sd_fill((uint8_t *)&cur->data + off, CHUNK);
        off += CHUNK;
        if (off == TX_BYTES) {
            off = 0;
            cur->status = DATA_ENTRY_PENDING;
            got++;
            cur = (volatile rfc_dataEntryGeneral_t *)cur->pNextEntry;
        }
    }
    uint16_t st = opTx.status;
    rf_abort();
    if (streaming) {
        CPUdelay(160000);                        // let the PC stop sending
        while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
        uputs("\nFMTXSTOP frames="); uputdec(up_frames);
        uputs(" drop="); uputdec(up_drop);
        uputs(" underrun="); uputdec(af_under);
        uputs(" consumed="); uputdec(af_consumed); uputs("\n");
    }
    uputs("fmtx: refilled="); uputdec(got);
    uputs(" status during="); uputhex32(st);
    uputs(" after abort="); uputhex32(opTx.status); uputs("\n");
}

static void do_tone(const char *p) {
    uint32_t khz = 433920, hz = 1000, dev = 20, secs = 3, pwr = 0x9413;
    if (parse_dec(&p, &khz) && parse_dec(&p, &hz) && parse_dec(&p, &dev) && parse_dec(&p, &secs))
        parse_hex32(&p, &pwr);
    if (!tx_tune(khz, dev, pwr)) return;
    float w = 6.2831853f * (float)hz / BITRATE, w2 = w * w;   // Taylor, no libm (w < 0.4)
    osc_kc = 1.0f - w2 / 2 + w2 * w2 / 24 - w2 * w2 * w2 / 720;
    osc_ks = w * (1.0f - w2 / 6 + w2 * w2 / 120 - w2 * w2 * w2 / 5040);
    osc_c = 1.0f; osc_s = 0.0f;
    streaming = false;
    run_tx(secs ? secs : 3);
}

static void do_stream(const char *p) {
    uint32_t khz = 433920, dev = 20, pwr = 0x9413;
    if (parse_dec(&p, &khz) && parse_dec(&p, &dev)) parse_hex32(&p, &pwr);
    if (!tx_tune(khz, dev, pwr)) return;
    streaming = true;
    run_tx(0);
    streaming = false;
}

// play [kHz [dev [pwr [loop]]]]: transmit the clip stored at CLIP_ADDR.
static void do_play(const char *p) {
    uint32_t khz = 433920, dev = 20, pwr = 0x9413, loop = 0;
    if (parse_dec(&p, &khz) && parse_dec(&p, &dev) && parse_hex32(&p, &pwr)) parse_dec(&p, &loop);
    const uint32_t *h = (const uint32_t *)CLIP_ADDR;
    uint32_t rate = h[1], n = h[2];
    if (h[0] != CLIP_MAGIC || rate < 4000 || rate > 100000 || n < 2 ||
        n > CLIP_END - CLIP_ADDR - 16) {
        uputs("play: no valid clip at "); uputhex32(CLIP_ADDR); uputs(" (write one with fmclip.py)\n");
        return;
    }
    uputs("play: "); uputdec(n); uputs(" samples at "); uputdec(rate); uputs(" Hz = ");
    uputdec(n / rate); uputs(" s"); uputs(loop ? " (loop, any key stops)\n" : "\n");
    if (!tx_tune(khz, dev, pwr)) return;
    clip_p = (const int8_t *)(CLIP_ADDR + 16);
    clip_n = n; clip_pos = 0; clip_frac = 0;
    clip_step = rate * 16384u / 25000u;          // rate * 65536 / 100000, no 64-bit divide
    clip_loop = loop != 0; clip_done = false; clip_on = true;
    streaming = false;
    run_tx(0);
    clip_on = false;
}

// Bridge receive test: no radio. Expects byte[i] = i & 0xFF.
static void do_sink(const char *p) {
    bool ascii = kw(&p, "a");                 // 'sink a': printable pattern 0x20 + i % 95
    uint32_t n = 0, err = 0, first_err = 0xFFFFFFFF, idle = 0;
    while (UARTCharsAvail(UART0_BASE)) (void)UARTCharGetNonBlocking(UART0_BASE);
    uputs("SINKREADY\n");
    while (idle < 1500000) {                     // ~1.5 s without data ends it
        if (!UARTCharsAvail(UART0_BASE)) { CPUdelay(16); if (n) idle++; continue; }
        uint8_t c = (uint8_t)UARTCharGetNonBlocking(UART0_BASE);
        uint8_t want = ascii ? (uint8_t)(0x20 + n % 95) : (uint8_t)n;
        if (c != want) { err++; if (first_err == 0xFFFFFFFF) first_err = n; }
        n++; idle = 0;
    }
    uputs("SINK bytes="); uputdec(n); uputs(" errors="); uputdec(err);
    uputs(" first_err_at="); uputhex32(first_err);
    uputs(" rsr="); uputhex32(HWREG(UART0_BASE + 0x04)); uputs("\n");
    HWREG(UART0_BASE + 0x04) = 0;                // clear error flags
}

static void help(void) {
    uputs("fm_tx commands (decimal; pwr = raw PA value in hex):\n"
          "  tone [kHz [Hz [dev [s [pwr]]]]]  test tone (433920 1000 20 3 9413)\n"
          "  play [kHz [dev [pwr [loop]]]]     transmit the clip in flash (fmclip.py)\n"
          "  stream [kHz [dev [pwr]]]          audio from the PC (fmtx.py; bridge limited)\n"
          "  sink                              UART receive test (bridge_test.py)\n"
          "  h                                 help\n"
          "dev in 250 Hz steps; any byte stops 'tone'\n");
}

int main(void) {
    fpu_enable();
    SetupTrimDevice();
    uart_init();
    led_init();
    led_set(true);
    uputs("\n=== fm_tx (CatSniffer v3) ===\n");
    help();
    static char line[64];
    for (;;) {
        uputs("fm_tx> ");
        ugets(line, sizeof line);
        const char *p = line;
        if (kw(&p, "tone"))        do_tone(p);
        else if (kw(&p, "stream")) do_stream(p);
        else if (kw(&p, "play"))   do_play(p);
        else if (kw(&p, "sink"))   do_sink(p);
        else if (kw(&p, "h") || kw(&p, "?")) help();
        else if (*p) uputs("unknown command (h for help)\n");
    }
}
