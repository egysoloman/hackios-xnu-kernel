#!/usr/bin/env python3
"""Exercise the PMK8550 power-on log reader against a bounded MMIO model of the v7 arbiter.

Checks that the reader only issues read commands, stays inside SDAM 0x40..0xbf and the HLOS
registers it names, decodes a known log, reports bad layouts without stopping the boot, and
orders entries exactly as pmic-pon-log.c pmic_pon_log_parse()/pmic_pon_log_read_entry() do
(a transliteration of those two functions is the reference for randomised logs).
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
buttons = (DEV / "annibale_buttons.c").read_text()


def function(name):
    start = buttons.index(name + "(")
    end = buttons.index("{", start) + 1
    depth = 1
    while depth:
        depth += (buttons[end] == "{") - (buttons[end] == "}")
        end += 1
    return buttons[start:end]


constants = buttons[buttons.index("#define ARB_CORE_PHYS"):buttons.index("static vm_offset_t arb_core")]
start = buttons.index("struct peripheral {")
peripheral = buttons[start:buttons.index("};", start) + 2]
assert '#include "annibale_pon_log.inc"' in buttons

source = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uintptr_t vm_offset_t;
#define NSEC_PER_USEC 1000
#ifndef __printflike
#define __printflike(a, b) __attribute__((__format__(__printf__, a, b)))
#endif
''' + constants + peripheral + r'''
static vm_offset_t arb_core, arb_cnfg, arb_obsrvr;
static struct { uint64_t reads, failed, total_ns, longest_ns, last_ns; } bus;
static uint64_t ticks;
static unsigned maps, reads, lock_depth, map_fail, read_fail, cases;
static uint32_t version, count, enabled, read_status;
static bool present, identity;
/* channel -> ppid; the registers of each modelled peripheral */
#define CHANNELS 8
static uint32_t ppid_of[CHANNELS];
static uint8_t regs[CHANNELS][256];
static unsigned command_channel, command_reg, command_count;
static char out[1 << 16];
static size_t out_len;

static int capture(const char *format, ...) {
    va_list list;
    va_start(list, format);
    int n = vsnprintf(out + out_len, sizeof(out) - out_len, format, list);
    va_end(list);
    assert(n >= 0 && out_len + (size_t)n < sizeof(out));
    out_len += (size_t)n;
    return n;
}
#define printf capture
static uint64_t mach_absolute_time(void) { return ticks += 1000; }
static void nanoseconds_to_absolutetime(uint64_t n, uint64_t *o) { *o = n; }
static void absolutetime_to_nanoseconds(uint64_t n, uint64_t *o) { *o = n; }
static void annibale_spmi_lock(void) { assert(!lock_depth++); }
static void annibale_spmi_unlock(void) { assert(lock_depth-- == 1); }
static bool annibale_platform_is_annibale(void) { return identity; }
static bool PE_parse_boot_argn(const char *key, void *o, unsigned length) {
    assert(length == 4 && !strcmp(key, "pon_log"));
    if (present) *(uint32_t *)o = enabled;
    return present;
}
static vm_offset_t ml_io_map(vm_offset_t address, unsigned length) {
    maps++;
    assert((address == ARB_CORE_PHYS && length == ARB_CORE_SIZE) ||
           (address == ARB_CNFG_PHYS && length == ARB_CNFG_SIZE) ||
           (address == ARB_OBSRV_PHYS && length == ARB_OBSRV_SIZE));
    return maps == map_fail ? 0 : address;
}
static uint32_t rd(vm_offset_t a) {
    if (a == ARB_CORE_PHYS + ARB_VERSION) return version;
    if (a == ARB_CORE_PHYS + ARB_FEATURES) return count;
    if (a >= ARB_CORE_PHYS + 0x2000 && a < ARB_CORE_PHYS + ARB_CORE_SIZE) {
        unsigned apid = (a - ARB_CORE_PHYS - 0x2000) / 4;
        return apid < CHANNELS ? ppid_of[apid] << 8 : 0;
    }
    if (a >= ARB_CNFG_PHYS && a < ARB_CNFG_PHYS + ARB_CNFG_SIZE) return 0;
    assert(a >= ARB_OBSRV_PHYS && a < ARB_OBSRV_PHYS + 0x20 * CHANNELS);
    unsigned ch = (a - ARB_OBSRV_PHYS) / 0x20, off = (a - ARB_OBSRV_PHYS) % 0x20;
    assert(ch == command_channel);
    if (off == CH_STATUS) return reads == read_fail ? read_status : STATUS_DONE;
    assert(off == CH_RDATA0 || off == CH_RDATA1);
    uint32_t v = 0;
    for (unsigned i = 0; i < 4; i++) {
        unsigned k = (off == CH_RDATA1 ? 4 : 0) + i;
        if (k < command_count) v |= (uint32_t)regs[ch][command_reg + k] << (8 * i);
    }
    return v;
}
static void wr(vm_offset_t a, uint32_t value) {
    assert(lock_depth == 1);
    assert(a >= ARB_OBSRV_PHYS && a < ARB_OBSRV_PHYS + 0x20 * CHANNELS && (a - ARB_OBSRV_PHYS) % 0x20 == CH_CMD);
    unsigned opc = value >> 27;
    command_channel = (a - ARB_OBSRV_PHYS) / 0x20;
    command_reg = (value >> 4) & 0xff;
    command_count = (value & 7) + 1;
    assert(opc == (command_count > 4 ? OPC_EXT_READL : OPC_EXT_READ));
    assert(!(value & ~((31u << 27) | 0xff0u | 7u)));
    uint32_t ppid = ppid_of[command_channel];
    if (ppid == 0x013)
        assert((command_reg == 0x04 && command_count == 2) || (command_reg == 0x52 && command_count == 2));
    else
        assert((ppid == 0x074 || ppid == 0x075) && command_reg >= 0x40 && command_reg + command_count <= 0xc0);
    reads++;
}
''' + "static const char *\n" + function("spmi_read") + "\nstatic void\n" + function("find_channel") + "\n" + (
    DEV / "annibale_pon_log.inc").read_text() + r'''

/* pmic-pon-log.c pmic_pon_log_parse() and pmic_pon_log_read_entry(), with nvmem reads made on regs[] */
static int reference(unsigned sdams, uint8_t list[][4]) {
    enum { START = 0x4B, END = 0xBF, FIFO = END - START + 1, ENTRY = 4 };
    const unsigned channel[2] = { 5, 6 };
    int addr_end = regs[5][0x46], sdam_end = regs[5][0x47], max = FIFO * sdams / ENTRY, n = 0;
    if (addr_end < START || addr_end > END || sdam_end >= (int)sdams) return -1;
    int fifo_index_end = sdam_end * FIFO + addr_end - START;
    int fifo_index_start = fifo_index_end - max * ENTRY;
    if (fifo_index_start < 0) fifo_index_start += FIFO * sdams;
    for (int i = 0; i < max; i++) {
        int index = (fifo_index_start + i * ENTRY) % (FIFO * (int)sdams);
        int s = index / FIFO, addr = index % FIFO + START;
        uint8_t b[4];
        if (addr + ENTRY - 1 > END) {
            int len = FIFO - index % FIFO;
            memcpy(b, &regs[channel[s]][addr], len);
            memcpy(b + len, &regs[channel[(s + 1) % sdams]][START], ENTRY - len);
        } else {
            memcpy(b, &regs[channel[s]][addr], ENTRY);
        }
        if (!(b[0] | b[1] | b[2] | b[3])) continue;
        memcpy(list[n++], b, 4);
    }
    return n;
}

/* the entries the reader printed on its raw lines, in order */
static int printed(uint8_t list[][4]) {
    int n = 0;
    for (const char *p = out; (p = strstr(p, " raw:")) != NULL;) {
        p += 5;
        const char *eol = strchr(p, '\n');
        unsigned s, e, d;
        int used;
        while (p < eol && sscanf(p, " %2x:%2x:%4x%n", &s, &e, &d, &used) == 3) {
            list[n][0] = s; list[n][1] = e; list[n][2] = d >> 8; list[n][3] = d & 0xff;
            n++; p += used;
        }
        assert(p == eol);
    }
    return n;
}

static void setup(void) {
    arb_core = arb_cnfg = arb_obsrvr = 0;
    maps = reads = lock_depth = map_fail = read_fail = 0;
    version = ARB_VERSION_7; count = CHANNELS; enabled = 1; present = false; identity = true;
    read_status = STATUS_DONE | STATUS_FAILURE;
    memset(ppid_of, 0, sizeof(ppid_of)); memset(regs, 0, sizeof(regs));
    ppid_of[3] = 0x013; ppid_of[5] = 0x074; ppid_of[6] = 0x075; ppid_of[7] = 0x174;
    regs[3][0x04] = 0x01; regs[3][0x05] = 0x09; regs[3][0x52] = 0x07; regs[3][0x53] = 0x80;
    regs[5][0x44] = regs[6][0x44] = 4; regs[5][0x45] = 1;
    regs[5][0x46] = 0x4B; regs[5][0x47] = 0;
    out_len = 0; out[0] = 0;
}

static void run(void) {
    uint8_t before[CHANNELS][256];
    memcpy(before, regs, sizeof(regs));
    cases++;
    annibale_pon_log();
    assert(!lock_depth && !memcmp(before, regs, sizeof(regs)));
}

/* write entries oldest first as the PBS would, starting at FIFO byte `at` of SDAM `s` */
static void push(const uint8_t (*list)[4], unsigned n, unsigned sdams, unsigned at) {
    const unsigned channel[2] = { 5, 6 };
    unsigned total = 117 * sdams;
    for (unsigned i = 0; i < n * 4; i++, at = (at + 1) % total)
        regs[channel[at / 117]][0x4B + at % 117] = list[i / 4][i % 4];
    regs[5][0x46] = 0x4B + at % 117;
    regs[5][0x47] = at / 117;
}

static bool has(const char *text) { return strstr(out, text) != NULL; }

int main(void) {
    static const uint8_t known[][4] = {
        {1, 0x01, 0x00, 0x87}, {3, 0x0e, 0, 0},                                         /* boot -2: power key */
        {3, 0x06, 0x00, 0x84}, {4, 0x07, 0, 7}, {5, 0x09, 0, 0}, {5, 0x0c, 0xc0, 0},     /* PS_HOLD hard reset */
        {1, 0x01, 0x00, 0x85}, {1, 0x0d, 0, 0}, {3, 0x0e, 0, 0},
        {0, 0x09, 0x00, 0x40}, {0, 0x16, 0x10, 0x00}, {0, 0x0b, 0x12, 0x34},              /* UVLO, SID7 watchdog */
        {1, 0x01, 0x71, 0xc2}, {3, 0x08, 0, 2}, {3, 0x0e, 0, 0},
        {9, 0x06, 0x7a, 0x55},                                                            /* trailing, unknown */
    };
    const unsigned n_known = sizeof(known) / sizeof(known[0]);
    uint8_t want[64][4], got[64][4];

    setup(); identity = false; run(); assert(!maps && !reads && !out_len);
    setup(); present = true; enabled = 0; run(); assert(!maps && !reads && !out_len);
    setup(); version = 0x50000000; run(); assert(!reads && has("not a v7 arbiter layout; boot continues"));
    setup(); count = 0; run(); assert(!reads && has("not a v7"));
    setup(); map_fail = 2; run(); assert(!reads && has("arbiter mapping failed"));

    /* the known log, written across the SDAM boundary */
    setup(); push(known, n_known, 2, 117 - 6); run();
    assert(has("pmic-pon: PMK8550 pon_hlos type 0x1 subtype 0x9; PS_HOLD reset type 7 (HARD_RESET), enabled\n"));
    assert(has(", 16 entries, 3 power-ons; newest last\n"));
    assert(has("pmic-pon: boot -2: reset none fault none pon KPDPWR_N\n"));
    assert(has("pmic-pon: boot -1: reset PS_HOLD@ON type HARD_RESET fault none fundamental pbl=XVDD,DVDD s3=none pon HARD_RESET\n"));
    assert(has("pmic-pon: this boot: reset none fault SID0 r1=UVLO@FAULT fault SID7 r2=FAULT_WATCHDOG@FAULT fault-pbs-pc 0x1234 pon USB_CHARGER warm-count 2\n"));
    assert(has("pmic-pon: after this boot's power-on: reset SID7/PID0xa5/IRQ5@UNKNOWN fault none pon none\n"));
    assert(has("pmic-pon: this boot raw: 00:09:0040 00:16:1000 00:0b:1234 01:01:71c2 03:08:0002 03:0e:0000\n"));
    assert(printed(got) == (int)n_known && !memcmp(got, known, sizeof(known)));
    assert(!has("boot continues"));

    /* the HLOS half missing does not stop the log */
    setup(); ppid_of[3] = 0; push(known, 2, 2, 0); run();
    assert(has("pon_hlos (ppid 0x013) not readable") && has("this boot: reset none fault none pon KPDPWR_N"));

    /* layouts the reader refuses */
    setup(); regs[5][0x46] = 0x4A; run(); assert(has("push pointer outside the FIFO; boot continues"));
    setup(); regs[5][0x46] = 0xC0; run(); assert(has("push pointer outside the FIFO"));
    setup(); regs[5][0x47] = 2; run(); assert(has("push SDAM index beyond"));
    setup(); regs[5][0x45] = 2; run(); assert(has("more SDAMs than the device tree names"));
    setup(); regs[5][0x44] = 3; run(); assert(has("capacity ends before the FIFO"));
    setup(); regs[6][0x44] = 0; run(); assert(has("capacity ends before the FIFO"));
    setup(); ppid_of[6] = 0; run(); assert(has("no arbiter channel with that exact ppid"));
    setup(); ppid_of[5] = 0; run(); assert(has("no arbiter channel with that exact ppid"));
    setup(); ppid_of[6] = 0; regs[5][0x45] = 0; push(known, 3, 1, 100); run();
    assert(has("log of 1 SDAM(s)") && has("this boot: reset none fault none pon KPDPWR_N"));
    const unsigned errors[] = { 0, STATUS_FAILURE, STATUS_DENIED, STATUS_DROPPED };
    for (unsigned i = 0; i < 4; i++) {
        for (unsigned at = 3; at <= 34; at += 31) {   /* the first SDAM read and the last read of the second */
            setup(); read_fail = at; read_status = errors[i] ? STATUS_DONE | errors[i] : 0; run();
            assert(has("power-on log not read: ") && has("; boot continues"));
        }
    }

    /* random logs: the same entries, in the same order, as the vendor reader */
    srand(1);
    for (unsigned round = 0; round < 4000; round++) {
        setup();
        unsigned sdams = 1 + rand() % 2;
        regs[5][0x45] = sdams - 1;
        if (sdams == 1) ppid_of[6] = 0;
        for (unsigned s = 0; s < sdams; s++)
            for (unsigned r = 0x4B; r <= 0xBF; r++)
                regs[5 + s][r] = (rand() % 4) ? rand() & 0xff : 0;
        if (round % 3 == 0) {
            unsigned zero = rand() % (117 * sdams);
            for (unsigned k = 0; k < 117 * sdams / 2; k++, zero = (zero + 1) % (117 * sdams))
                regs[5 + zero / 117][0x4B + zero % 117] = 0;
        }
        regs[5][0x46] = 0x4B + rand() % 117;
        regs[5][0x47] = rand() % sdams;
        run();
        int n = reference(sdams, want);
        assert(n >= 0 && printed(got) == n && !memcmp(got, want, (size_t)n * 4));
        assert(has("; newest last\n") && !has("boot continues"));
    }
    printf("annibale pon log: %u cases passed\n", cases);
    fputs(out, stdout);
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="annibale-pon-test-") as directory:
    cfile = Path(directory) / "test.c"
    binary = Path(directory) / "test"
    cfile.write_text(source)
    subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", "-std=c11", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", str(cfile), "-o", str(binary)], check=True)
    result = subprocess.run([str(binary)], check=True, stdout=subprocess.PIPE, text=True)
    print(result.stdout.splitlines()[-1] if result.stdout else "")
