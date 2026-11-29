#!/usr/bin/env python3
"""Host ASan+UBSan tests of the K90 motor's FIFO stream (annibale_haptic.c, hv_haptic=4).

The stream arithmetic (annibale_haptic_stream.inc: decimation, lookahead, strength curve, bounds) is
compiled as it is; the register sequences of annibale_haptic.c (configure, fifo_start/feed/stop,
fault_free) are taken out of the driver and run against a model of the haptics block's registers
and FIFO. No device is touched.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DIR = ROOT / "xnu/files/bsd/dev/annibale"
DRIVER = (DIR / "annibale_haptic.c").read_text()


def extract_function(source, name):
    match = re.search(r"(?:static\s+)?(?:bool|void|uint32_t|int)\s+" + name + r"\([^;]*?\)\s*\{", source)
    assert match, f"missing {name}"
    pos, depth = match.end(), 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos] + "\n"


FUNCTIONS = ["hap_read", "hap_put", "boost_enable", "module_enable", "clear_faults", "configure",
             "fifo_level", "fifo_feed", "fifo_start", "fifo_stop", "fault_free"]

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ANNIBALE_AUDIO_RATE 48000
#include "annibale_haptic_data.h"
#include "annibale_haptic_stream.inc"

/* ---- the kernel around the driver's functions --------------------------------------------- */
static int level = 4;
static uint32_t fifo_vmax_mv = WF_VMAX_MV;
static bool configured, playing, broken, written;
static struct { uint16_t ppid, apid; bool found, ours; uintptr_t channel; } pbuf[3] = {
    { HAP_DRIVER, 648, true, true, 1 }, { HAP_PATTERN, 649, true, true, 1 }, { HAP_BOOST, 650, true, true, 1 } };
static struct haptic_stream stream;
static int stream_lock, spin_held;
static void lck_spin_lock(int *l) { (void)l; assert(spin_held == 0); spin_held++; }
static void lck_spin_unlock(int *l) { (void)l; assert(spin_held == 1); spin_held--; }
static char said[512];
static int say(const char *format, ...) {
    va_list list;
    va_start(list, format);
    int n = vsnprintf(said, sizeof(said), format, list);
    va_end(list);
    return n;
}
static void wait_ms(uint32_t ms) { (void)ms; }
static void spin_us(uint32_t us) { (void)us; }
static uint64_t fake_now = 1000000;
static uint64_t now_us(void) { return fake_now; }
RUN_STRUCT

/* ---- the haptics block: registers, the FIFO, and a log of every write ------------------------ */
static uint8_t regs[0x10000];
static int8_t fifo[16384];
static uint32_t fifo_len, fifo_played;
static uint8_t sticky_fault;                    /* fault bits FAULT_CLR does not clear */
static struct { uint16_t addr; uint8_t count, bytes[8]; } log_[4096];
static unsigned logged;

static const char *spmi_write16(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count) {
    assert(spin_held == 0 && count >= 1 && count <= EXT_WRITEL_MAX);
    assert((ppid == HAP_DRIVER && addr >> 8 == 0xf0) || (ppid == HAP_PATTERN && addr >> 8 == 0xf1) ||
           (ppid == HAP_BOOST && addr >> 8 == 0xf2) || (addr >> 8 == 0));
    if (addr >> 8 == 0) {
        addr |= ppid == HAP_DRIVER ? 0xf000 : ppid == HAP_PATTERN ? 0xf100 : 0xf200;   /* callers that pass reg & 0xff */
    }
    assert(logged < sizeof(log_) / sizeof(log_[0]));
    log_[logged].addr = addr;
    log_[logged].count = (uint8_t)count;
    memcpy(log_[logged].bytes, bytes, count);
    logged++;
    if (addr == HAP_PTN_FIFO_DIN) {
        assert(count == HAP_FIFO_DIN_NUM);
        for (uint32_t i = 0; i < count; i++) {
            assert(fifo_len - fifo_played < HAP_FIFO_BYTES);
            fifo[fifo_len++ % sizeof(fifo)] = (int8_t)bytes[i];
        }
        return NULL;
    }
    if (addr == HAP_CFG_FAULT_CLR) {
        regs[HAP_CFG_FAULT_STATUS] &= (uint8_t)(~bytes[0] | sticky_fault);
        return NULL;
    }
    if (addr == HAP_PTN_MEM_OP_ACCESS && (bytes[0] & HAP_MEM_FLUSH_RELOAD)) {
        fifo_len = fifo_played = 0;
    }
    for (uint32_t i = 0; i < count; i++) {
        regs[addr + i] = bytes[i];
    }
    return NULL;
}

static const char *spmi_read16(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count) {
    (void)ppid;
    assert(spin_held == 0);
    if (addr == HAP_CFG_STATUS_DATA) {
        uint32_t fill = fifo_len - fifo_played;
        assert(count == 2 && regs[HAP_CFG_MOD_STATUS_SEL] == HAP_STATUS_FIFO_SEL &&
               regs[HAP_CFG_MOD_STATUS_XT] == HAP_STATUS_FIFO_XT);
        bytes[0] = (uint8_t)(((fill >> 8) & HAP_FIFO_FILL_MSB_MASK) | (fill == 0 ? HAP_FIFO_EMPTY_FLAG : 0));
        bytes[1] = (uint8_t)fill;
        return NULL;
    }
    memcpy(bytes, &regs[addr], count);
    return NULL;
}

static void play(uint32_t samples) {
    assert(regs[HAP_CFG_SPMI_PLAY] & HAP_PLAY);
    fifo_played += samples < fifo_len - fifo_played ? samples : fifo_len - fifo_played;
}

static unsigned last_write_to(uint16_t addr) {
    for (unsigned i = logged; i-- > 0;) if (log_[i].addr == addr) return i;
    return ~0u;
}

DRIVER_FUNCTIONS

/* ---- the stream's arithmetic -------------------------------------------------------------- */
static int16_t pcm[48000 * 2];

static uint32_t sine(int16_t *out, uint32_t count, double hz, double amplitude, uint32_t phase) {
    for (uint32_t i = 0; i < count; i++) {
        out[i] = (int16_t)lrint(amplitude * 32767 * sin(2 * M_PI * hz * (phase + i) / 48000));
    }
    return count;
}

static uint32_t take_all(int8_t *out, uint32_t most) {
    return stream_take(&stream, out, most);
}

static void test_silence(void) {
    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    pcm[100] = SILENT_BELOW;                    /* at the threshold is still silence */
    stream_push_pcm(&stream, pcm, 48000);
    assert(stream_queued(&stream) == 0 && !stream.burst && stream.told.bursts == 0);
}

static void test_tap(void) {
    int8_t out[STREAM_RING];
    uint32_t n, lead = 240, length = 960;      /* 5 ms of silence, 20 ms at 174 Hz */

    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + lead, length, 174, 0.8, 0);
    stream_push_pcm(&stream, pcm, lead + length + 48000 / 10);
    assert(!stream.burst && stream.told.bursts == 1);
    n = take_all(out, sizeof(out));
    /* the leading silence dropped, the burst and its STREAM_GAP_US of silence queued */
    assert(n >= length / 6 + STREAM_SAMPLES(STREAM_GAP_US) - 2 && n <= length / 6 + STREAM_SAMPLES(STREAM_GAP_US) + 2);
    assert(out[0] != 0);
    for (uint32_t i = n - STREAM_SAMPLES(STREAM_GAP_US) + 2; i < n; i++) assert(out[i] == 0);
    /* 0.8 of full scale on the strength curve: 0.8^0.4428 = 0.906 of 127 */
    assert(stream.told.peak_out >= 113 && stream.told.peak_out <= 117);
    /* a burst of k half cycles has k - 1 crossings inside it: tell() counts one more a burst */
    uint32_t hz = (stream.told.crossings + stream.told.bursts) * STREAM_RATE_HZ / (2 * stream.told.voiced);
    assert(hz >= 160 && hz <= 185);
    assert(stream.told.limited == 0);
}

static void test_limiter(uint32_t full_scale_mv) {
    int8_t out[STREAM_RING];
    uint32_t n, transient = STREAM_SAMPLES(TRANSIENT_US), hold = 127 * VMAX_MV / full_scale_mv;
    int peak_early = 0, peak_late = 0;

    stream_init(&stream, full_scale_mv);
    sine(pcm, 48000 / 4, 174, 1.0, 0);         /* 250 ms at full scale */
    stream_push_pcm(&stream, pcm, 48000 / 4);
    stream_end(&stream);
    n = take_all(out, sizeof(out));
    assert(n == 2000);
    for (uint32_t i = 0; i < n; i++) {
        int v = out[i] < 0 ? -out[i] : out[i];
        if (i < transient) peak_early = v > peak_early ? v : peak_early;
        else peak_late = v > peak_late ? v : peak_late;
    }
    assert(peak_early >= 126);                  /* the transient window plays at the FIFO's VMAX */
    assert(peak_late <= (int)hold);             /* after it, never over vmax-mv */
    assert(peak_late * full_scale_mv / 127 <= VMAX_MV);
    assert(peak_late >= (int)hold - 2);         /* held down, not cut off */
    assert((stream.told.limited > 0) == (full_scale_mv > VMAX_MV) && stream.told.dropped == 0);
}

static void test_chunks(void) {
    int8_t whole[STREAM_RING], pieces[STREAM_RING];
    uint32_t a, b, total = 48000 / 10;

    sine(pcm, total, 150, 0.6, 0);
    stream_init(&stream, WF_VMAX_MV);
    stream_push_pcm(&stream, pcm, total);
    stream_end(&stream);
    a = take_all(whole, sizeof(whole));
    stream_init(&stream, WF_VMAX_MV);
    for (uint32_t done = 0; done < total; done += 7) {
        stream_push_pcm(&stream, pcm + done, total - done < 7 ? total - done : 7);
    }
    stream_end(&stream);
    b = take_all(pieces, sizeof(pieces));
    assert(a == b && a == total / 6 && !memcmp(whole, pieces, a));
}

static void test_overflow(void) {
    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48000, 174, 0.3, 0);
    stream_push_pcm(&stream, pcm, 48000);
    assert(stream_queued(&stream) == STREAM_RING && stream.ahead_n == STREAM_AHEAD &&
           stream.told.dropped == 8000 - STREAM_RING - STREAM_AHEAD);
    stream_flush(&stream);
    assert(stream_queued(&stream) == 0 && !stream.burst);
}

static void test_click(void) {
    int8_t out[STREAM_RING];
    uint32_t cycle = (STREAM_RATE_HZ * 10 + VIB_CAL_F0_DECIDHZ / 2) / VIB_CAL_F0_DECIDHZ;

    stream_init(&stream, WF_VMAX_MV);
    stream_push_click(&stream, 9);
    assert(!stream.burst && stream_queued(&stream) == cycle + STREAM_SAMPLES(STREAM_GAP_US));
    take_all(out, sizeof(out));
    assert(cycle == 46 && out[11] >= 125 && out[34] <= -125 && out[0] == 0);
    for (uint32_t i = 1; i < cycle / 2; i++) assert(out[i] > 0 && out[cycle / 2 + i] < 0);
    stream_init(&stream, WF_VMAX_MV);
    stream_push_click(&stream, 3);
    take_all(out, sizeof(out));
    assert(out[11] >= 75 && out[11] <= 80);    /* 3/9 of full scale on the curve: 0.333^0.4428 = 0.615 */
}

/* the taps of intensity 1.0, 0.6 and 0.3 as iOS rendered them: at the HAL's STRONG/MEDIUM/LIGHT ratios */
static uint32_t tap_peak(double amplitude, double hz) {
    int8_t out[STREAM_RING];
    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + 480, 48000 * 3 / 2 / (uint32_t)hz, hz, amplitude, 0);   /* one and a half cycles */
    stream_push_pcm(&stream, pcm, 48000 / 10);
    assert(!stream.burst);
    take_all(out, sizeof(out));
    return stream.told.peak_out;
}

static void test_strength(void) {
    uint32_t strong = tap_peak(12417 / 32768.0, 193), medium = tap_peak(6391 / 32768.0, 226), light = tap_peak(2596 / 32768.0, 200);
    assert(strong >= 80 && strong <= 85);      /* 0.379^0.4428 = 0.651 of 127 */
    assert(medium * 100 >= strong * 72 && medium * 100 <= strong * 78);
    assert(light * 100 >= strong * 47 && light * 100 <= strong * 53);
    assert(tap_peak(1.0, 174) == 127);         /* full scale stays full scale */
}

/* the gain is the same across a tap: its sine keeps its shape, scaled */
static void test_shape(void) {
    int8_t out[STREAM_RING];
    uint32_t n, first = 0;
    int16_t *in;
    double ratio = 0;

    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + 600, 48000 * 3 / 2 / 174, 174, 0.15, 0);
    stream_push_pcm(&stream, pcm, 48000 / 10);
    n = take_all(out, sizeof(out));
    in = pcm + 600;
    while (first < n && out[first] == 0) first++;
    for (uint32_t i = first; i < first + 30 && i < n; i++) {
        double x = (in[(i - first) * 6] + in[(i - first) * 6 + 1] + in[(i - first) * 6 + 2] + in[(i - first) * 6 + 3] +
                    in[(i - first) * 6 + 4] + in[(i - first) * 6 + 5]) / 6.0 * 127 / 32767;
        if (fabs(x) < 8) continue;
        if (ratio == 0) ratio = out[i] / x;
        assert(fabs(out[i] / x - ratio) <= 0.06 * ratio + 1.0 / fabs(x));
    }
    assert(ratio > 2.7 && ratio < 3.0);        /* 0.15 of full scale on the curve: 0.15^-0.557 = 2.88 */
}

/* a tap's quiet tail keeps the tap's gain: the envelope falls slowly, the tail is not boosted on its own */
static void test_tail(void) {
    int8_t out[STREAM_RING];
    uint32_t n, cycle = 48000 / 174, head = cycle * 3 / 2;
    int tap = 0, tail = 0;

    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + 480, head, 174, 0.4, 0);
    sine(pcm + 480 + head, 2 * cycle, 174, 0.04, head);
    stream_push_pcm(&stream, pcm, 48000 / 10);
    n = take_all(out, sizeof(out));
    for (uint32_t i = 0; i < n; i++) {
        int v = out[i] < 0 ? -out[i] : out[i];
        if (i < head / 6) tap = v > tap ? v : tap;
        else if (i > head / 6 + STREAM_AHEAD) tail = v > tail ? v : tail;
    }
    /* the tail at a tenth of the tap stays near a tenth of it; on its own it would get 0.04^-0.557 = 6x */
    assert(tap >= 80 && tail * 100 <= tap * 14);
}

/* a continuous vibration: the curve's kick in the window, its own level after, under vmax-mv */
static void test_continuous(void) {
    int8_t out[STREAM_RING];
    uint32_t n, transient = STREAM_SAMPLES(TRANSIENT_US);
    int early = 0, late = 0;

    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48000 / 4, 112, 8451 / 32768.0, 0);
    stream_push_pcm(&stream, pcm, 48000 / 4);
    n = take_all(out, sizeof(out));
    for (uint32_t i = 0; i < n; i++) {
        int v = out[i] < 0 ? -out[i] : out[i];
        if (i < transient) early = v > early ? v : early;
        if (i > transient + 400) late = v > late ? v : late;
    }
    assert(early >= 66 && early <= 72);        /* 0.258^0.4428 = 0.549 of 127 */
    assert(late >= 31 && late <= 35);          /* 0.258 of 127: the waveform's own level */
}

/* iOS stops writing in the middle of a burst: stream_end queues what was ahead */
static void test_writer_stops(void) {
    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48 * 9, 174, 0.7, 0);            /* 9 ms, no silence after */
    stream_push_pcm(&stream, pcm, 48 * 9);
    assert(stream.burst && stream.ahead_n == STREAM_AHEAD && stream_queued(&stream) == 72 - STREAM_AHEAD);
    stream_end(&stream);
    assert(!stream.burst && stream.ahead_n == 0 && stream_queued(&stream) == 72);
}

/* ---- the driver's register sequences --------------------------------------------------- */
static void reset_block(void) {
    memset(regs, 0, sizeof(regs));
    fifo_len = fifo_played = 0;
    sticky_fault = 0;
    logged = 0;
    broken = playing = configured = written = false;
    regs[HAP_CFG_VMAX_HDRM] = 0x80;             /* bits outside [6:0] are kept */
    regs[HAP_CFG_AUTORES_CFG] = HAP_AUTORES_EN | 0x0b;
    regs[HAP_PTN_FIFO_PLAY_RATE] = 0x30;        /* the pattern memory's rate in [7:4] is kept */
    regs[HAP_CFG_CAL_EN] = HAP_CAL_RC_CLK_AUTO | 0x01;
}

static void test_configure(void) {
    reset_block();
    level = 4;
    fifo_vmax_mv = WF_VMAX_MV;
    assert(configure() && configured && !broken);
    assert(regs[HAP_CFG_VMAX] == WF_VMAX_MV / VMAX_STEP_MV);
    assert(regs[HAP_CFG_VMAX_HDRM] == (0x80 | 1000 / VMAX_HDRM_STEP_MV));
    assert(regs[HAP_CFG_AUTORES_CFG] == 0x0b);
    assert(regs[HAP_PTN_MMAP_FIFO] == HAP_MMAP_FIFO_ALL);
    assert(regs[HAP_CFG_DRV_WF_SEL] == 0x11 && regs[HAP_CFG_BRAKE_MODE] == 0x41);
    assert(regs[HAP_CFG_TLRA_HIGH] == (LRA_PERIOD_US / 5) >> 8 && regs[HAP_CFG_TLRA_HIGH + 1] == (uint8_t)(LRA_PERIOD_US / 5));
    assert(!memcmp(&regs[HAP_PTN_BRAKE_SAMPLES], "\xff\x3f\x1f\0\0\0\0\0", 8));
    assert(last_write_to(HAP_CFG_SPMI_PLAY) == ~0u);   /* configuring plays nothing */

    reset_block();
    fifo_vmax_mv = CUSTOM_VMAX_MV;
    assert(configure());
    assert(regs[HAP_CFG_VMAX] == CUSTOM_VMAX_MV / VMAX_STEP_MV && regs[HAP_CFG_VMAX_HDRM] == (0x80 | 1500 / VMAX_HDRM_STEP_MV));

    reset_block();
    level = 3;                                  /* DIRECT_PLAY keeps the device tree's vmax-mv */
    assert(configure());
    assert(regs[HAP_CFG_VMAX] == VMAX_MV / VMAX_STEP_MV && regs[HAP_CFG_VMAX_HDRM] == (0x80 | 500 / VMAX_HDRM_STEP_MV));
    level = 4;
    fifo_vmax_mv = WF_VMAX_MV;
}

static void test_stream_sequence(void) {
    uint32_t filled = 0, wrote = 0;
    unsigned flush, din_first, din_last, play_at;

    reset_block();
    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48000 / 10, 174, 0.5, 0);
    stream_push_pcm(&stream, pcm, 48000 / 10); /* 800 samples come, the burst going on */
    regs[HAP_CFG_FAULT_STATUS] = 0x04;          /* a short circuit flagged before, which clearing clears */
    assert(fifo_start(false) && playing && !broken);
    assert(regs[HAP_CFG_FAULT_STATUS] == 0);
    assert(regs[HAP_PTN_FIFO_PLAY_RATE] == (0x30 | HAP_FIFO_RATE_8KHZ));
    assert((regs[HAP_CFG_RC_CLK_CAL_COUNT] & 0x03) == RC_CLK_CAL_COUNT >> 8 &&
           regs[HAP_CFG_RC_CLK_CAL_COUNT + 1] == (RC_CLK_CAL_COUNT & 0xff));
    assert(regs[HAP_CFG_CAL_EN] == (HAP_CAL_RC_CLK_MANUAL | 0x01));
    flush = ~0u;
    for (unsigned i = 0; i < logged; i++) {
        if (log_[i].addr == HAP_PTN_MEM_OP_ACCESS && log_[i].bytes[0] == HAP_MEM_FLUSH_RELOAD) { flush = i; break; }
    }
    din_first = ~0u;
    for (unsigned i = 0; i < logged; i++) if (log_[i].addr == HAP_PTN_FIFO_DIN) { din_first = i; break; }
    din_last = last_write_to(HAP_PTN_FIFO_DIN);
    play_at = last_write_to(HAP_CFG_SPMI_PLAY);
    assert(flush < din_first && din_last < play_at && play_at == logged - 1);
    assert(log_[flush + 1].addr == HAP_PTN_MEM_OP_ACCESS && log_[flush + 1].bytes[0] == 0);
    assert(regs[HAP_CFG_SPMI_PLAY] == (HAP_PLAY | HAP_SRC_FIFO));
    assert(fifo_len == STREAM_FEED_MAX && stream_queued(&stream) == 800 - STREAM_AHEAD - STREAM_FEED_MAX);
    assert(run.wrote == STREAM_FEED_MAX && run.took == STREAM_FEED_MAX && run.fed == STREAM_FEED_MAX &&
           run.played_us == fake_now && !run.dry);

    /* fed as it plays, never over the FIFO's room, always four samples a write */
    play(100);
    assert(fifo_feed(false, &filled, &wrote) && filled == STREAM_FEED_MAX - 100 && wrote == STREAM_FEED_MAX);
    assert(fifo_len == 2 * STREAM_FEED_MAX);
    fifo_len = fifo_played + HAP_FIFO_BYTES - 2;  /* two samples of room: nothing fits a write of four */
    logged = 0;
    assert(fifo_feed(false, &filled, &wrote) && logged == 0 && wrote == 0);
    fifo_len = fifo_played;

    /* a partial group waits while the burst goes on, and is padded once it is over */
    stream_flush(&stream);
    stream.head += 3;
    stream.ring[(stream.head - 3) % STREAM_RING] = 5;
    stream.ring[(stream.head - 2) % STREAM_RING] = 6;
    stream.ring[(stream.head - 1) % STREAM_RING] = 7;
    logged = 0;
    assert(fifo_feed(false, &filled, &wrote) && logged == 0 && wrote == 0 && stream_queued(&stream) == 3);
    assert(fifo_feed(true, &filled, &wrote) && logged == 1 && wrote == 4 && log_[0].count == 4 && stream_queued(&stream) == 0);
    assert(!memcmp(log_[0].bytes, "\x05\x06\x07\x00", 4));

    /* the end: play off, the FIFO's rate and the RC clock back to what every other source uses */
    play(16);
    assert(fifo_stop() && !playing);
    assert(regs[HAP_CFG_SPMI_PLAY] == HAP_SRC_FIFO);
    assert(regs[HAP_PTN_FIFO_PLAY_RATE] == (0x30 | HAP_FIFO_RATE_T_LRA));
    assert(regs[HAP_CFG_CAL_EN] == (HAP_CAL_RC_CLK_AUTO | 0x01));
}

static void test_faults(void) {
    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = HAP_FAULT_ZX_TIMEOUT;
    sticky_fault = HAP_FAULT_ZX_TIMEOUT;        /* the zero-cross timeout alone plays on */
    assert(fault_free("in a test") && !broken);

    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = 0x04;
    sticky_fault = 0x04;                        /* a short circuit that stays: given up on */
    assert(!fault_free("in a test") && broken);

    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = 0x01;
    sticky_fault = 0x01;
    stream_init(&stream, WF_VMAX_MV);
    stream_push_click(&stream, 5);
    assert(!fifo_start(true) && broken && last_write_to(HAP_CFG_SPMI_PLAY) == ~0u);
}

int main(void) {
    test_silence();
    test_tap();
    test_limiter(WF_VMAX_MV);
    test_limiter(CUSTOM_VMAX_MV);
    test_limiter(VMAX_MV);
    test_chunks();
    test_overflow();
    test_click();
    test_strength();
    test_shape();
    test_tail();
    test_continuous();
    test_writer_stops();
    test_configure();
    test_stream_sequence();
    test_faults();
    puts("haptic stream tests passed");
    return 0;
}
'''


def main():
    data = (DIR / "annibale_haptic_data.h").read_text()
    # the device tree's numbers the voltage bounds come from (qcom,hv-haptics@f000)
    for name, value in (("VMAX_MV", 0x514), ("WF_VMAX_MV", 0xe10), ("CUSTOM_VMAX_MV", 0x206c),
                        ("RC_CLK_CAL_COUNT", 0x23a), ("LRA_PERIOD_US", 0x1652)):
        match = re.search(r"#define\s+" + name + r"\s+(0x[0-9a-fA-F]+|\d+)\b", data)
        assert match and int(match.group(1), 0) == value, name
    # the boot-arg can only move the FIFO's VMAX between vmax-mv and custom_vmax_mv
    assert re.search(r"fifo_vmax_mv\s*=\s*fifo_vmax_mv\s*<\s*VMAX_MV\s*\?\s*VMAX_MV\s*:\s*fifo_vmax_mv\s*>\s*"
                     r"CUSTOM_VMAX_MV\s*\?\s*CUSTOM_VMAX_MV\s*:\s*fifo_vmax_mv;", DRIVER)
    functions = "".join(extract_function(DRIVER, name) for name in FUNCTIONS)
    run_struct = re.search(r"static struct \{[^}]*\} run;", DRIVER)
    assert run_struct, "missing the stream's run record"
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / "haptic.c"
        binary = Path(tmp) / "haptic"
        source.write_text(HARNESS.replace("DRIVER_FUNCTIONS", functions).replace("RUN_STRUCT", run_struct.group(0)))
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined", "-fno-omit-frame-pointer",
                        "-I", str(DIR), str(source), "-o", str(binary)], check=True)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        print(result.stdout + result.stderr, end="")
        assert result.returncode == 0, result.returncode


if __name__ == "__main__":
    main()
