// SPDX-FileCopyrightText: 2026 Electronic Cats
// SPDX-License-Identifier: MIT
//
// walkie: half-duplex NBFM walkie-talkie for the CatSniffer v3 (CC1352P7).
// One board per PC; the PC side is walkie.py (mic, speaker, push-to-talk).
//
// RX (default): fm_rx's path - MCE IQ-dump patch, 50 kSps I/Q, M4 polar
// discriminator, 25 kHz audio. Squelch on the board: per 20.48 ms block the
// spread (std) of the instantaneous frequency is measured; with no carrier
// the discriminator sees wideband noise (spread ~10+ kHz), with a carrier it
// stays near the deviation. Squelched blocks are sent as a short "silent"
// message, so the PC never plays noise.
// TX (push-to-talk): fm_tx's path - 2-GFSK at 100 kbps as a 1-bit DAC driven
// by a 2nd-order sigma-delta, endless CMD_PROP_TX_ADV from a 4-entry ring.
// The RF core is rebooted on every RX <-> TX switch (the two use different
// MCE images).
//
// Console (921600 8N1):
//   walkie [kHz [dev [pwr [sq [kbps]]]]]  enter walkie mode (binary protocol below),
//                                   default 433920 20 9413 6000 100
//                                   kbps: TX sigma-delta bit rate, 100/200/400
//                                   dev: TX deviation, 250 Hz steps
//                                   pwr: raw PA value (hex); sq: squelch, Hz
//   h                               help
// Walkie mode, board -> PC (all messages start with A5):
//   A5 52                         now receiving
//   A5 5A seq16 spread16 + 512 x int16 LE   audio block (25 kHz), squelch open
//   A5 5C seq16 spread16          block squelched (512 samples of silence)
//   A5 54                         now transmitting
//   A5 43                         TX credit: room for one 512-sample frame
//   A5 45 where status16          radio error (where: 1 RX tune, 2 RX op ended,
//                                 3 TX tune, 4 TX op ended), then A5 51
//   A5 51                         left walkie mode (console prompt follows)
// PC -> board:
//   A5 54                         start TX (in RX)
//   A5 5A + 512 x int8            TX audio frame, 25 kHz (one per credit)
//   A5 5B                         end TX: play out the buffer, back to RX
//   A5 51                         leave walkie mode
// Safety: TX also ends after 2 s without audio from the PC.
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

static uint32_t w_khz = 433920, w_dev = 20, w_pwr = 0x9413, w_sq = 6000, w_kbps = 100;
static int sd_l = 4;                         // interpolation 25 kHz -> bit rate (kbps / 25)
static float sd_inv_l = 0.25f;
static uint8_t err_where;                    // 1 RX tune, 2 RX op ended, 3 TX tune, 4 TX op ended
static uint16_t err_status;

static inline void put(uint8_t c) { UARTCharPut(UART0_BASE, c); }
static inline void msg(uint8_t t) { put(0xA5); put(t); }
static float vsqrt(float x) { float r; __asm("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x)); return r; }

// ======================= RX (from fm_rx) =======================
#define IQ_PAIRS 1024                        // per entry: 20.48 ms at 50 kSps
#define IQ_HDR   12                          // partial entry header
#define IQ_ENT   (IQ_HDR + IQ_PAIRS * 3)
#define RAD2HZ   7957.747f                   // 50 kSps / (2 pi)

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
    HW_REG_OVERRIDE(0x5328, 0x070C),         // real I/Q
    (uint32_t)0xFFFFFFFF
};

static uint8_t ring[4][IQ_ENT] __attribute__((aligned(4)));
static dataQueue_t rxQueue;
static rfc_CMD_PROP_RX_t opRx;
static rfc_propRxOutput_t rxStats;
static rfc_CMD_PROP_RADIO_DIV_SETUP_PA_t opSetup;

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
static inline int s12(int v) { return (v & 0x800) ? v - 4096 : v; }

// 50 -> 25 kHz decimation filter: 31-tap Hamming low-pass, 6 kHz cutoff
// (-57 dB from 12.5 kHz up). The old 2-sample average only gave -13.5 dB at
// 21.6 kHz, so FM noise there (the strongest part, it rises with frequency)
// folded back onto 3.4 kHz.
#define DEC_N 31
static const float DEC_H[DEC_N] = {
    -1.618489660e-03f, -1.857104230e-03f, -1.082183868e-03f, 1.643029673e-03f,
    6.094524609e-03f, 9.407471150e-03f, 6.795308010e-03f, -4.879381366e-03f,
    -2.263375879e-02f, -3.563449648e-02f, -2.888313179e-02f, 8.476266086e-03f,
    7.475305596e-02f, 1.528948068e-01f, 2.162322919e-01f, 2.405835839e-01f,
    2.162322919e-01f, 1.528948068e-01f, 7.475305596e-02f, 8.476266086e-03f,
    -2.888313179e-02f, -3.563449648e-02f, -2.263375879e-02f, -4.879381366e-03f,
    6.795308010e-03f, 9.407471150e-03f, 6.094524609e-03f, 1.643029673e-03f,
    -1.082183868e-03f, -1.857104230e-03f, -1.618489660e-03f
};
static float ang[IQ_PAIRS];
static float dbuf[DEC_N - 1 + IQ_PAIRS];     // filter history + this block
static float fm_pi, fm_pq, fm_dc;
static bool sq_open;

// One entry of I/Q -> spread (Hz); if the squelch is open, 512 samples in out.
static uint32_t rx_block(const uint8_t *d, int16_t *out) {
    float s = 0.0f, s2 = 0.0f;
    for (int k = 0; k < IQ_PAIRS; k++, d += 3) {
        float i = (float)s12(d[0] | ((d[1] & 0xF) << 8));
        float q = (float)s12((d[1] >> 4) | (d[2] << 4));
        float a = fast_atan2f(q * fm_pi - i * fm_pq, i * fm_pi + q * fm_pq);  // x[n] conj(x[n-1])
        fm_pi = i; fm_pq = q;
        ang[k] = a; s += a; s2 += a * a;
    }
    float mean = s * (1.0f / IQ_PAIRS), var = s2 * (1.0f / IQ_PAIRS) - mean * mean;
    float hz = vsqrt(var > 0.0f ? var : 0.0f) * RAD2HZ;
    bool was = sq_open;
    sq_open = hz < (float)w_sq * (was ? 1.2f : 1.0f);   // hysteresis
    if (sq_open && !was) fm_dc = mean;                  // snap to the carrier offset
    float *dd = dbuf + DEC_N - 1;
    for (int k = 0; k < IQ_PAIRS; k++) {
        fm_dc += 0.0005f * (ang[k] - fm_dc);
        dd[k] = ang[k] - fm_dc;
    }
    for (int n = 0; n < IQ_PAIRS / 2; n++) {   // only the kept (odd) outputs
        const float *x = dbuf + 2 * n + 1;
        float acc = 0.0f;
        for (int j = 0; j < DEC_N; j++) acc += DEC_H[j] * x[j];
        float v = acc * 10430.4f * 4.0f;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        out[n] = (int16_t)v;
    }
    for (int j = 0; j < DEC_N - 1; j++) dbuf[j] = dbuf[IQ_PAIRS + j];
    return hz > 65535.0f ? 65535u : (uint32_t)hz;
}

static bool rx_start(void) {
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
    for (int i = 0; i < 4; i++) {
        rfc_dataEntryPartial_t *e = (rfc_dataEntryPartial_t *)ring[i];
        memset(e, 0, IQ_HDR);
        e->pNextEntry = ring[(i + 1) & 3];
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_PARTIAL;
        e->length = IQ_PAIRS * 3 + 4;
    }
    rxQueue.pCurrEntry = ring[0];
    rxQueue.pLastEntry = 0;
    if (op_is_error(rf_tune(&opSetup, w_khz))) return false;
    memset(&opRx, 0, sizeof opRx);
    opRx.commandNo = CMD_PROP_RX;
    opRx.condition.rule = COND_NEVER;
    opRx.pktConf.bRepeatOk = 1;
    opRx.pktConf.bVarLen = 1;
    opRx.rxConf.bIncludeHdr = 1;
    opRx.syncWord = 0x930B51DE;
    opRx.maxPktLen = 0;                        // the I/Q is one endless packet
    opRx.endTrigger.triggerType = TRIG_NEVER;
    opRx.pQueue = &rxQueue;
    memset(&rxStats, 0, sizeof rxStats);
    opRx.pOutput = (uint8_t *)&rxStats;
    rf_start_op((rfc_radioOp_t *)&opRx);       // never rf_run_op: nobody would recycle
    return true;
}

// Receive until the PC sends a command. Returns 'T', 'Q' or 'E' (RX error).
static int run_rx(void) {
    static int16_t blk[IQ_PAIRS / 2];
    if (!rx_start()) { err_where = 1; err_status = opSetup.status; return 'E'; }
    fm_pi = fm_pq = fm_dc = 0.0f;
    sq_open = false;
    memset(dbuf, 0, sizeof dbuf);
    msg(0x52);
    volatile rfc_dataEntryPartial_t *cur = (volatile rfc_dataEntryPartial_t *)ring[0];
    uint16_t seq = 0;
    int st = 0, ret = 0;
    while (!ret) {
        while (UARTCharsAvail(UART0_BASE)) {
            uint8_t c = (uint8_t)UARTCharGetNonBlocking(UART0_BASE);
            if (st && (c == 0x54 || c == 0x51)) { ret = c == 0x54 ? 'T' : 'Q'; break; }
            st = c == 0xA5;
        }
        if (*(volatile uint16_t *)&opRx.status & 0x0C00) {   // RX ended
            ret = 'E'; err_where = 2; err_status = opRx.status; break;
        }
        if (cur->status != DATA_ENTRY_FINISHED) continue;
        uint32_t hz = rx_block((const uint8_t *)&cur->rxData, blk);
        cur->nextIndex = 0;                    // recycle (SWRA571 scheme)
        ((volatile uint8_t *)cur)[8] = 0;      // pktStatus
        ((volatile uint8_t *)cur)[9] = 0;
        cur->status = DATA_ENTRY_PENDING;
        cur = (volatile rfc_dataEntryPartial_t *)cur->pNextEntry;
        msg(sq_open ? 0x5A : 0x5C);
        put(seq & 0xFF); put(seq >> 8); put(hz & 0xFF); put(hz >> 8);
        if (sq_open) {
            const uint8_t *b = (const uint8_t *)blk;
            for (int k = 0; k < IQ_PAIRS; k++) put(b[k]);
        }
        seq++;
    }
    rf_abort();
    return ret;
}

// ======================= TX (from fm_tx) =======================
#define TX_BYTES  256                        // 2048 bits = 20.48 ms
#define TX_ENT    (8 + TX_BYTES)
#define CHUNK     16                         // bytes per refill step (~70 us)
#define AF_N      8192                       // audio FIFO, samples (power of 2)
#define AF_BLK    512                        // samples per frame / credit

static uint32_t pOverridesTx[] = {           // SysConfig sub-1G 2-GFSK config
    ADI_2HALFREG_OVERRIDE(0, 16, 0x8, 0x8, 17, 0x1, 0x1),
    HW_REG_OVERRIDE(0x609C, 0x001C),
    (uint32_t)0x000688A3,
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),
    HW_REG_OVERRIDE(0x6028, 0x001A),
    (uint32_t)0x00F788D3,
    (uint32_t)0xFFFFFFFF
};

static uint8_t txRing[4][TX_ENT] __attribute__((aligned(4)));
static dataQueue_t txQueue;
static rfc_CMD_PROP_TX_ADV_t opTx;

static int8_t afifo[AF_N];
static uint32_t af_head, af_tail, af_consumed, af_starve;
static float af_prev, af_cur;
static int af_ph;

static inline float next_sample(void) {      // 25 kHz -> 100 kHz, linear interpolation
    if (af_ph == 0) {
        af_prev = af_cur;
        if (af_head != af_tail) {
            af_cur = (float)afifo[af_tail & (AF_N - 1)] * (1.0f / 128.0f);
            af_tail++; af_consumed++; af_starve = 0;
        } else { af_cur = 0.0f; af_starve++; }
    }
    float x = af_prev + (af_cur - af_prev) * (float)(af_ph + 1) * sd_inv_l;
    if (++af_ph == sd_l) af_ph = 0;
    if (x > 0.7f) x = 0.7f;                  // keeps the 2nd-order loop stable
    if (x < -0.7f) x = -0.7f;
    return x;
}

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
    }
}

static int up_state;
static uint32_t up_n, up_frames, up_drop;
static int uart_audio_poll(void) {           // 'B' end TX, 'Q' quit, 0 otherwise
    while (UARTCharsAvail(UART0_BASE)) {
        uint8_t c = (uint8_t)UARTCharGetNonBlocking(UART0_BASE);
        switch (up_state) {
        case 0: if (c == 0xA5) up_state = 1; break;
        case 1:
            if (c == 0x5A) { up_state = 2; up_n = 0; }
            else if (c == 0x5B) { up_state = 0; return 'B'; }
            else if (c == 0x51) { up_state = 0; return 'Q'; }
            else up_state = (c == 0xA5) ? 1 : 0;
            break;
        default:
            if (af_head - af_tail < AF_N) { afifo[af_head & (AF_N - 1)] = (int8_t)c; af_head++; }
            else up_drop++;
            if (++up_n == AF_BLK) { up_state = 0; up_frames++; }
        }
    }
    return 0;
}

// Transmit PC audio until end/quit/timeout. Returns 'R' (back to RX), 'Q' or 'E'.
static int run_tx(void) {
    rf_core_start(false);
    memset(&opSetup, 0, sizeof opSetup);
    opSetup.modulation.modType = 1;          // 2-GFSK
    opSetup.modulation.deviation = (uint16_t)w_dev;
    opSetup.symbolRate.preScale = 0xF;
    opSetup.symbolRate.rateWord = w_kbps * 0x10000u / 100u;   // 0x10000 = 100 kbps (prescale 15)
    opSetup.rxBw = 0x52;
    opSetup.preamConf.nPreamBytes = 1;
    opSetup.formatConf.nSwBits = 0x20;
    opSetup.formatConf.bMsbFirst = 1;
    opSetup.config.biasMode = 1;
    opSetup.txPower = (uint16_t)w_pwr;
    opSetup.intFreq = 0x8000;
    opSetup.pRegOverride = pOverridesTx;
    uint16_t ts = rf_tune(&opSetup, w_khz);
    if (op_is_error(ts)) { err_where = 3; err_status = ts; return 'E'; }

    sd_i1 = sd_i2 = 0.0f; sd_y = 1.0f;
    af_head = af_tail = af_consumed = af_starve = 0;
    af_prev = af_cur = 0.0f; af_ph = 0;
    up_state = 0; up_frames = up_drop = 0;
    uint32_t credits = 0;
    msg(0x54);
    for (; credits < AF_N / AF_BLK - 2; credits++) msg(0x43);
    int ret = 0;
    bool ending = false;
    for (uint32_t t = 0; af_head - af_tail < AF_N / 4 && t < 2000000 && !ret; t++) {  // pre-buffer ~80 ms
        int r = uart_audio_poll();
        if (r == 'Q') ret = 'Q';
        else if (r == 'B') ending = true;
        if (ending) break;
    }
    led_set(true);
    for (int i = 0; i < 4; i++) {
        rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)txRing[i];
        e->pNextEntry = txRing[(i + 1) & 3];
        e->status = DATA_ENTRY_PENDING;
        e->config.type = DATA_ENTRY_TYPE_GEN;
        e->config.lenSz = 0;
        e->config.irqIntv = 0;
        e->length = TX_BYTES;
        for (int o = 0; o < TX_BYTES; o += CHUNK) { sd_fill(&e->data + o, CHUNK); (void)uart_audio_poll(); }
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
    if (!ret) rf_start_op((rfc_radioOp_t *)&opTx);

    uint32_t off = 0;
    volatile rfc_dataEntryGeneral_t *cur = (volatile rfc_dataEntryGeneral_t *)txRing[0];
    while (!ret) {
        int r = uart_audio_poll();
        if (r == 'Q') { ret = 'Q'; break; }
        if (r == 'B') ending = true;
        if (ending && af_head == af_tail) { ret = 'R'; break; }       // played out
        if (af_starve > 2 * 25000) { ret = 'R'; break; }              // 2 s without audio
        while (!ending && credits * AF_BLK < af_consumed + AF_N - 2 * AF_BLK) { msg(0x43); credits++; }
        if (*(volatile uint16_t *)&opTx.status & 0x0C00) {   // op ended
            ret = 'E'; err_where = 4; err_status = opTx.status; break;
        }
        if (cur->status != DATA_ENTRY_FINISHED) continue;
        sd_fill((uint8_t *)&cur->data + off, CHUNK);
        off += CHUNK;
        if (off == TX_BYTES) {
            off = 0;
            cur->status = DATA_ENTRY_PENDING;
            cur = (volatile rfc_dataEntryGeneral_t *)cur->pNextEntry;
        }
    }
    rf_abort();
    led_set(false);
    return ret;
}

// ======================= console =======================
static void do_walkie(const char *p) {
    if (parse_dec(&p, &w_khz) && parse_dec(&p, &w_dev) && parse_hex32(&p, &w_pwr) && parse_dec(&p, &w_sq))
        parse_dec(&p, &w_kbps);
    if (w_kbps != 100 && w_kbps != 200 && w_kbps != 400) w_kbps = 100;
    sd_l = (int)(w_kbps / 25u); sd_inv_l = 1.0f / (float)sd_l;
    uputs("WALKIE "); uputdec(w_khz); uputs(" kHz dev "); uputdec(w_dev);
    uputs(" pwr "); uputhex32(w_pwr); uputs(" sq "); uputdec(w_sq); uputs(" Hz tx ");
    uputdec(w_kbps); uputs(" kbps\n");
    led_set(false);
    int r = run_rx();
    while (r == 'T' || r == 'R') r = (r == 'T') ? run_tx() : run_rx();
    if (r == 'E') {                          // A5 45 where status16, before the quit
        msg(0x45); put(err_where); put(err_status & 0xFF); put(err_status >> 8);
    }
    msg(0x51);
    if (r == 'E') {
        uputs("\nwalkie: radio error where="); uputdec(err_where);
        uputs(" status="); uputhex32(err_status); uputs("\n");
    }
    uputs("\nwalkie: done\n");
    led_set(true);
}

static void help(void) {
    uputs("walkie commands:\n"
          "  walkie [kHz [dev [pwr [sq]]]]  walkie-talkie mode (use walkie.py),\n"
          "                                 default 433920 20 9413 6000\n"
          "  h                              help\n");
}

int main(void) {
    fpu_enable();
    SetupTrimDevice();
    uart_init();
    led_init();
    led_set(true);
    uputs("\n=== walkie (CatSniffer v3) ===\n");
    help();
    static char line[64];
    for (;;) {
        uputs("walkie> ");
        ugets(line, sizeof line);
        const char *p = line;
        if (kw(&p, "walkie")) do_walkie(p);
        else if (kw(&p, "h") || kw(&p, "?")) help();
        else if (*p) uputs("unknown command (h for help)\n");
    }
}
