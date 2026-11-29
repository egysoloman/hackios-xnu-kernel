/*
 * The vibration motor of the REDMI K90 (annibale, SM8750 "sun"): a linear resonant actuator driven by
 * the haptics block of the PMIC -- TI/Qualcomm's "hv-haptics" (HAP), not a chip on I2C. It is reached over SPMI through the version 7 register layout of the
 * arbiter, which Linux reads in drivers/spmi/spmi-pmic-arb.c and which nothing here had spoken to yet.
 *
 * Everything belonging to this phone is from its own device tree (the merged DT of docs/analysis,
 * node qcom,hv-haptics@f000) and from the vendor driver, qcom-hv-haptics.c (mainline never took it):
 * first that of a phone of this same platform, kernel_oneplus_sm8750 branch "sixteen", then
 * Xiaomi's own for this phone, MiCode Xiaomi_Kernel_OpenSource branch annibale-w-oss. The block
 * answers there as HAP530_HV (revision 5). Only the sequences these uses need are distilled here --
 * open-loop: no closed-loop calibration, no interrupts (polled):
 *
 *   SPMI       the arbiter of the first bus, spmi@c42d000: core@c400000 (its version, and which
 *              peripheral each channel is, from 0x2000), cnfg@c42d000 (who owns each channel),
 *              chnls@c500000 (write channels, 0x1000 each), obsrvr@c440000 (read channels: ours, the
 *              application processor's, system 0, at 0x8000 + 0x20 per channel). The haptics block
 *              answers as three SPMI peripherals of the PMIH010X at slave 7: 0x7f0 the driver
 *              (HAP), 0x7f1 its pattern engine, 0x7f2 its boost regulator -- the device tree's
 *              qcom,hv-haptics@f000, under qcom,pmih010x@7, with reg <0xf000 0xf100 0xf200>.
 *   the motor  5714 us as the device tree says (lra-period-us 0x1652: its period, open-loop written
 *              to the driver in steps of 5 us); 1300 mV (vmax-mv) in steps of 50 mV; the brake
 *              pattern ff 3f 1f over eight steps (qcom,brake-pattern), closed-loop brake mode 1,
 *              sine-shaped brake and drive waveforms (both sig-shape 1), sine gain 0.
 *   the motor for iOS (hv_haptic=4)  what iOS plays on its "Actuator" device -- the drive waveform
 *              of an iPhone's Taptic Engine, rendered by the 'vzzz' device's actuator_general chain --
 *              is written by the HAL plug-in (userland/src/services/audio_plugin_actuator.inc) to
 *              /dev/annibale-haptic as 48 kHz samples of one channel, and played as it is: streamed
 *              into the pattern engine's FIFO as 8 kHz PCM, the way the vendor plays its streamed
 *              effects (haptics_load_custom_effect: FIFO source, auto resonance off, VMAX of its
 *              own). The FIFO's VMAX is haptic_vmax_mv (the device tree's wf-vmax-mv, 3600 mV, by
 *              default; at most its custom_vmax_mv, 8300 mV); annibale_haptic_stream.inc puts a
 *              burst's first six motor periods on its strength curve and holds the drive to vmax-mv
 *              after them.
 *
 * hv_haptic=N picks how far it goes, 4 when no boot-arg says (the POCO X5 Pro motor's `haptic=1..5' is its own):
 *
 *   hv_haptic=1  a look, reading only: the arbiter's table, the three SPMI peripherals' revisions,
 *                the driver's fault and status registers as Android's driver leaves them.
 *   hv_haptic=2  ... the driver module enabled and configured (faults cleared, VMAX and its
 *                headroom, the motor's period, brake, waveforms, auto resonance off, the memory
 *                all FIFO), every write read back; nothing played.
 *   hv_haptic=3  ... and one short direct drive for 30 ms at haptic_amp=N of 255 (0x60 by default):
 *                a blind test run says through the fault register whether the motor moved.
 *   hv_haptic=4  ... and the motor for iOS until the run ends: /dev/annibale-haptic, iOS's waveform
 *                streamed into the FIFO at haptic_vmax_mv=N (1300..8300 mV, 3600 by default).
 *
 * Limits, whatever asks: a fault the driver reports that clearing does not clear (short circuit,
 * auto resonance error, the high-power rail not ready), a write that does not read back, a channel
 * nobody owns for us, and the driver module is disabled and nothing more is done for the rest of the
 * run; no vibration longer than HAPTIC_MAX_MS, after which the motor rests for as long; VMAX never
 * above the device tree's custom_vmax_mv, and no drive above its vmax-mv beyond TRANSIENT_US of a
 * burst. The FIFO's data port and the command registers (FAULT_CLR, the FIFO flush) are the writes
 * that cannot be read back. At the run's end (and on a panic's way out) the driver module is
 * disabled. Nothing is written to the PMIC but this block's registers.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>
#include <sys/uio.h>

/* the constants: this phone's device tree and the vendor driver, distilled; data only */
#include "annibale_haptic_data.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

static vm_offset_t arb_core, arb_cnfg, arb_obsrvr;
static int level;
static uint32_t amplitude = 0x60;                       /* level 3's DIRECT_PLAY, of 255 at vmax-mv */
static uint32_t fifo_vmax_mv = WF_VMAX_MV;              /* level 4's VMAX: the FIFO's full scale */
static bool configured, playing, broken, leaving;
static bool written;                            /* something was written: the way out disables the module, configured or not */

/* every line to the loader's log as well (and to the console when that may be written) */
static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (leaving || !ml_get_interrupts_enabled() ||
	    disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
	return length;
}

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

static void
wait_ms(uint32_t ms)
{
	if (leaving) {
		spin_us(ms * 1000);
	} else {
		delay_for_interval(ms, NSEC_PER_MSEC);
	}
}

static struct {
	uint16_t        ppid;                             /* slave << 8 | function: 0x7f0, 0x7f1, 0x7f2 -- slave 7 (PMIH010X #7), function 0xf0..0xf2 */
	uint16_t        apid;                             /* the channel it is reached through */
	bool            found, ours;                      /* and whether the system that may write is ours */
	vm_offset_t     channel;                          /* its write channel, mapped once known (648 to 650 on this phone) */
} pbuf[3] = { { HAP_DRIVER }, { HAP_PATTERN }, { HAP_BOOST } };

static bool
found_ppid(uint16_t ppid)
{
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].ppid == ppid) {
			return pbuf[i].found;
		}
	}
	return false;
}

/*
 * One transfer at a time through the arbiter (Linux holds one lock for the bus as well): a read goes
 * through the read window and is answered in it, a write through the write window, the address being
 * the 16 bits of the PMIC's and the channel that peripheral's. Returns NULL, or what went wrong.
 */
static const char *
spmi_read16_once(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count)
{
	vm_offset_t channel;
	uint64_t start, now, interval;
	uint32_t status = 0, data[2] = { 0, 0 };
	const char *problem = NULL;
	int apid = -1;

	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].found && pbuf[i].ppid == ppid) {
			apid = pbuf[i].apid;
		}
	}
	if (apid < 0) {
		return "no channel is that peripheral";
	}
	nanoseconds_to_absolutetime(TRANSACT_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	channel = arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * (uint32_t)apid;

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((rd(channel + CH_STATUS) & (STATUS_DONE | STATUS_DROPPED | STATUS_FAILURE | STATUS_DENIED)) == 0 &&
	       rd(channel + CH_STATUS) != 0 && mach_absolute_time() - start < interval) {
		spin_us(1);
	}
	wr(channel + CH_CMD, CMD_OPC(count > 4 ? OPC_EXT_READL : OPC_EXT_READ) | CMD_REG(addr & 0xff) | (count - 1));
	start = mach_absolute_time();
	do {
		status = rd(channel + CH_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	if (status & STATUS_DONE) {
		data[0] = rd(channel + CH_RDATA0);
		data[1] = count > 4 ? rd(channel + CH_RDATA1) : 0;
	}
	annibale_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		problem = "no answer from the arbiter";
	} else if (status & STATUS_DENIED) {
		problem = "the arbiter refuses";
	} else if (status & STATUS_FAILURE) {
		problem = "the transfer failed (nobody at that address?)";
	} else if (status & STATUS_DROPPED) {
		problem = "the transfer was dropped";
	} else {
		for (uint32_t i = 0; i < count; i++) {
			bytes[i] = (uint8_t)(data[i / 4] >> (8 * (i % 4)));
		}
	}
	return problem;
}

static const char *
spmi_read16(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 15; tries++) {
		problem = spmi_read16_once(ppid, addr, bytes, count);
		if (problem == NULL || (strcmp(problem, "the transfer was dropped") != 0 &&
		    strcmp(problem, "no answer from the arbiter") != 0)) {
			break;
		}
		spin_us(100);
	}
	return problem;
}

static const char *
spmi_write16_once(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count)
{
	vm_offset_t channel;
	uint64_t start, now, interval;
	uint32_t status = 0;
	const char *problem = NULL;
	int apid = -1;

	channel = 0;
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].found && pbuf[i].ppid == ppid) {
			apid = pbuf[i].apid;
			channel = pbuf[i].channel;
			if (!pbuf[i].ours) {
				problem = "the arbiter lets another system write that peripheral";
			}
		}
	}
	if (apid < 0 && problem == NULL) {
		return "no channel is that peripheral";
	}
	if (problem != NULL) {
		return problem;
	}
	if (channel == 0) {
		return "the peripheral's write channel is not mapped";
	}
	nanoseconds_to_absolutetime(TRANSACT_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	uint32_t w0 = 0, w1 = 0;

	for (uint32_t i = 0; i < count && i < 8; i++) {
		if (i < 4) {
			w0 |= (uint32_t)bytes[i] << (8 * i);
		} else {
			w1 |= (uint32_t)bytes[i] << (8 * (i - 4));
		}
	}

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((rd(channel + CH_STATUS) & (STATUS_DONE | STATUS_DROPPED | STATUS_FAILURE | STATUS_DENIED)) == 0 &&
	       rd(channel + CH_STATUS) != 0 && mach_absolute_time() - start < interval) {
		spin_us(1);
	}
	wr(channel + CH_WDATA0, w0);
	if (count > 4) {
		wr(channel + CH_WDATA1, w1);
	}
	/* Extended Register Write Long for every write: the short form left annibale_torch.c's register unchanged */
	wr(channel + CH_CMD, CMD_OPC(OPC_EXT_WRITEL) | CMD_REG(addr & 0xff) | (count - 1));
	start = mach_absolute_time();
	do {
		status = rd(channel + CH_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	annibale_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		problem = "no answer from the arbiter";
	} else if (status & STATUS_DENIED) {
		problem = "the arbiter refuses";
	} else if (status & STATUS_FAILURE) {
		problem = "the transfer failed";
	} else if (status & STATUS_DROPPED) {
		problem = "the transfer was dropped";
	}
	return problem;
}

static const char *
spmi_write16(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 15; tries++) {
		problem = spmi_write16_once(ppid, addr, bytes, count);
		if (problem == NULL || (strcmp(problem, "the transfer was dropped") != 0 &&
		    strcmp(problem, "no answer from the arbiter") != 0)) {
			break;
		}
		spin_us(100);
	}
	return problem;
}

/* one register, with the write read back and compared (the house rule) */
static bool
hap_read(uint16_t ppid, uint16_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = spmi_read16(ppid, reg, bytes, count);

	if (problem != NULL) {
		say("haptic: reading %#06x gave: %s\n", reg, problem);
		broken = true;
		return false;
	}
	return true;
}

static bool
hap_put(uint16_t ppid, uint16_t reg, uint8_t value, bool quiet)
{
	uint8_t back = 0;

	if (spmi_write16(ppid, reg, &value, 1) != NULL || !hap_read(ppid, reg, &back, 1)) {
		say("haptic: writing %#06x = %#04x did not go through\n", reg, value);
		broken = true;
		return false;
	}
	if (back != value) {
		say("haptic: %#06x = %#04x read back %#04x\n", reg, value, back);
		broken = true;
		return false;
	}
	if (!quiet) {
		say("haptic: %#06x = %#04x\n", reg, value);
	}
	return true;
}

/* Which channel is each of the three peripherals, and who may write it (all of them, for all anyone
 * here asks, answer through one apid or a couple: Linux keeps the first whose system may write). */
static bool
find_peripherals(void)
{
	uint32_t version = rd(arb_core + ARB_VERSION), channels = rd(arb_core + ARB_FEATURES) & 0x7ff;

	say("haptic: the arbiter is version %#010x with %u channels\n", version, channels);
	if (version < ARB_VERSION_7) {
		say("haptic: this layout (v7) was not expected: nothing more is done\n");
		return false;
	}
	if (channels > APID_MAX) {
		channels = APID_MAX;
	}
	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = rd(arb_core + APID_MAP(n)), ppid;
		unsigned owner;

		if (map == 0) {
			continue;
		}
		ppid = (map >> 8) & 0xfff;
		for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
			if ((uint16_t)ppid != pbuf[i].ppid) {
				continue;
			}
			owner = rd(arb_cnfg + APID_OWNER(n)) & 7;
			say("haptic: channel %u is haptics function %#x, written by system %u%s\n", n, ppid & 0xff, owner,
			    (map & (1u << 24)) ? ", which also gets its interrupts" : "");
			if (!pbuf[i].found || owner == ARB_SYSTEM) {
				pbuf[i].found = true;
				pbuf[i].apid = (uint16_t)n;
				pbuf[i].ours = owner == ARB_SYSTEM;
			}
		}
	}
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (!pbuf[i].found) {
			say("haptic: no channel of the arbiter is haptics function %#x\n", pbuf[i].ppid & 0xff);
		} else if (pbuf[i].ours) {
			/* (the whole 4 MB of write channels cannot be mapped this early in the boot: kmem_alloc fails) */
			pbuf[i].channel = ml_io_map(ARB_CHNLS_PHYS + ARB_CHANNEL_SIZE * pbuf[i].apid, ARB_CHANNEL_SIZE);
		}
	}
	if (!pbuf[0].found || !pbuf[1].found || !pbuf[2].found) {
		say("haptic: missing peripherals: driver=%d pattern=%d boost=%d\n",
		    pbuf[0].found, pbuf[1].found, pbuf[2].found);
		return false;
	}
	if (!pbuf[0].ours || !pbuf[1].ours || !pbuf[2].ours) {
		say("haptic: peripherals not owned by APPS: driver=%d pattern=%d boost=%d\n",
		    pbuf[0].ours, pbuf[1].ours, pbuf[2].ours);
		return false;
	}
	if (pbuf[0].channel == 0 || pbuf[1].channel == 0 || pbuf[2].channel == 0) {
		say("haptic: failed to map write channels for haptics peripherals\n");
		return false;
	}
	return true;
}

static void
show_state(const char *why)
{
	uint8_t rev[2], fault = 0, rt = 0, hpwr = 0, imp[2] = { 0, 0 }, ready = 0;

	say("haptic: %s:\n", why);
	if (hap_read(HAP_DRIVER, HAP_CFG_REVISION, rev, 2)) {
		say("haptic:   the driver's revision %#02x.%#02x\n", rev[1], rev[0]);
	}
	if (hap_read(HAP_PATTERN, HAP_PTN_REVISION, rev, 2)) {
		say("haptic:   the pattern engine's revision %#02x.%#02x\n", rev[1], rev[0]);
	}
	if (found_ppid(HAP_BOOST)) {
		uint8_t bstatus = 0;

		if (hap_read(HAP_BOOST, 0, rev, 2)) {
			say("haptic:   the boost's revision %#02x.%#02x\n", rev[1], rev[0]);
		}
		if (hap_read(HAP_BOOST, HAP_BOOST_STATUS, &bstatus, 1)) {
			say("haptic:   boost status %#02x\n", bstatus);
		}
	}
	hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1);
	hap_read(HAP_DRIVER, HAP_CFG_INT_RT_STS, &rt, 1);
	hap_read(HAP_DRIVER, HAP_CFG_HPWR_INTF, &hpwr, 1);
	hap_read(HAP_DRIVER, HAP_CFG_RT_LRA_IMPED, imp, 2);
	hap_read(HAP_PATTERN, HAP_PTN_FIFO_READY, &ready, 1);
	say("haptic:   fault %#02x, real-time status %#02x, hpwr %#02x, impedance %u mohm, fifo ready %#02x\n", fault, rt, hpwr,
	    (unsigned)imp[0] | (unsigned)imp[1] << 8, ready);
	if (fault != 0) {
		say("haptic:   (a fault is set: under-voltage, over-current, over-temperature, or the boost's -- see the vendor's bits at 0x0c)\n");
	}
}

static bool
boost_enable(bool enable)
{
	uint8_t value = enable ? HAP_BOOST_EN : 0;

	if (!pbuf[2].found || !pbuf[2].ours) {
		say("haptic: boost converter peripheral not accessible\n");
		return false;
	}
	if (!hap_put(HAP_BOOST, HAP_BOOST_EN_CTL, value, false)) {
		say("haptic: failed to %s boost converter\n", enable ? "enable" : "disable");
		return false;
	}
	if (enable) {
		uint8_t bstatus = 0, hw_ctrl = 0x01;

		(void)spmi_write16(HAP_BOOST, HAP_BOOST_HW_CTRL, &hw_ctrl, 1);
		for (int i = 0; i < 25; i++) {
			wait_ms(1);
			if (hap_read(HAP_BOOST, HAP_BOOST_STATUS, &bstatus, 1) && (bstatus & HAP_BOOST_VREG_OK)) {
				break;
			}
		}
		say("haptic: boost converter ready, status %#02x\n", bstatus);
	}
	return true;
}

static bool
module_enable(bool enable)
{
	uint8_t value = 0;

	if (!hap_read(HAP_DRIVER, HAP_CFG_EN_CTL, &value, 1)) {
		return false;
	}
	value = enable ? HAP_EN : 0;
	if (enable) {
		spin_us(100);                 /* (the vendor's: a moment before enabling, or the hardware's debounce blocks it) */
	}
	return hap_put(HAP_DRIVER, HAP_CFG_EN_CTL, (uint8_t)value, true);
}

static bool
clear_faults(uint8_t *fault_out)
{
	uint8_t clear = HAP_FAULT_CLR_ALL, fault = 0, b_en = HAP_BOOST_EN;

	(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &b_en, 1);
	if (spmi_write16(HAP_DRIVER, HAP_CFG_FAULT_CLR, &clear, 1) != NULL ||
	    !hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	for (int retry = 0; retry < 6 && fault != 0; retry++) {
		wait_ms(2);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &b_en, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_FAULT_CLR, &clear, 1);
		(void)hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1);
	}
	/* the zero-cross timeout alone: a missed sensing of the motor's back-EMF, not a power fault */
	if (fault == HAP_FAULT_ZX_TIMEOUT) {
		static unsigned told;

		if (told++ < TOLD_EVENTS) {
			say("haptic: zero-cross timeout (fault 0x10) left after clearing: not a power fault, playing on\n");
		}
		fault = 0;
	}
	if (fault_out != NULL) {
		*fault_out = fault;
	}
	return fault == 0;
}

/*
 * The block configured for `level': VMAX vmax-mv for DIRECT_PLAY (level 3) or fifo_vmax_mv for the
 * FIFO (level 4), and the boost's headroom over it by the vendor's rule for a motor under 15 ohm
 * (haptics_set_vmax_mv: 500 mV, 1000 mV over 3500 mV, 1500 mV over 7000 mV); auto resonance off,
 * as the vendor plays both DIRECT_PLAY and its FIFO effects; the whole memory for the FIFO, as the
 * vendor lays it out with nothing preloaded (haptics_mmap_init).
 */
static bool
configure(void)
{
	uint32_t period_us = LRA_PERIOD_US;
	uint32_t tlra = period_us / 5;
	uint32_t vmax_mv = level == 4 ? fifo_vmax_mv : VMAX_MV;
	uint32_t headroom_mv = vmax_mv > 7000 ? 1500 : vmax_mv > 3500 ? 1000 : 500;
	uint8_t two[2], eight[8], fault = 0, no_autosd = 0, value = 0;

	written = true;
	if (!boost_enable(true)) {
		return false;
	}
	if (!module_enable(true)) {
		return false;
	}
	wait_ms(2);
	/* Keep boost active instead of entering auto-shutdown between taps */
	(void)spmi_write16(HAP_DRIVER, HAP_CFG_AUTO_SHUTDOWN, &no_autosd, 1);
	if (!clear_faults(&fault)) {
		say("haptic: the fault status is %#04x after clearing\n", fault);
		broken = true;
		return false;
	}
	_Static_assert(VIB_CAL_Z_MOHM < 15000, "the headroom rule below is the vendor's for motors under 15 ohm");
	if (!hap_put(HAP_DRIVER, HAP_CFG_VMAX, (uint8_t)(vmax_mv / VMAX_STEP_MV), false) ||
	    !hap_read(HAP_DRIVER, HAP_CFG_VMAX_HDRM, &value, 1) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_VMAX_HDRM, (uint8_t)((value & 0x80) | headroom_mv / VMAX_HDRM_STEP_MV), false) ||
	    !hap_read(HAP_DRIVER, HAP_CFG_AUTORES_CFG, &value, 1) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_AUTORES_CFG, (uint8_t)(value & ~HAP_AUTORES_EN), false) ||
	    !hap_put(HAP_PATTERN, HAP_PTN_MMAP_FIFO, HAP_MMAP_FIFO_ALL, false)) {
		return false;
	}
	two[0] = (uint8_t)(tlra >> 8);                    /* (the vendor writes the two bytes of 0x5c together, high first; */
	two[1] = (uint8_t)tlra;                           /* its [3:0] mask falls out of the value itself at 5714 us)      */
	if (spmi_write16(HAP_DRIVER, HAP_CFG_TLRA_HIGH & 0xff, two, 2) != NULL) {
		say("haptic: writing the motor's period %#x us gave a problem\n", period_us);
		broken = true;
		return false;
	}
	if (!hap_put(HAP_DRIVER, HAP_CFG_BRAKE_MODE, (1u << 6) | 0x01, false)) {  /* closed-loop brake, sine-shaped, gain 0 */
		return false;
	}
	memcpy(eight, brake_samples, sizeof(eight));
	if (spmi_write16(HAP_PATTERN, HAP_PTN_BRAKE_SAMPLES & 0xff, eight, 8) != NULL) {
		say("haptic: writing the brake pattern gave a problem\n");
		broken = true;
		return false;
	}
	if (!hap_put(HAP_DRIVER, HAP_CFG_DRV_WF_SEL, 0x10 | 0x01, false)) {       /* two's complement, sine drive */
		return false;
	}
	configured = true;
	say("haptic: the driver and boost converter are configured: %u mV (headroom %u mV), %u us period (cal f0 %u.%u Hz), "
	    "brake ff 3f 1f, sine waveforms, auto resonance off, module enabled\n",
	    vmax_mv, headroom_mv, period_us, VIB_CAL_F0_DECIDHZ / 10, VIB_CAL_F0_DECIDHZ % 10);
	return true;
}

/* one direct drive of `ms' at `amp': what level 3 plays */
static bool
drive(uint8_t amp, uint32_t ms)
{
	uint8_t fault = 0;

	(void)clear_faults(NULL);
	if (!hap_put(HAP_PATTERN, HAP_PTN_DIRECT_PLAY, amp, true) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_PLAY | HAP_BRAKE_EN | HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = true;
	wait_ms(ms);
	if (!hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = false;
	wait_ms(10);                                      /* (the brake does its work over some periods) */
	if (!hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	if (fault != 0 && !clear_faults(&fault)) {
		say("haptic: the fault register reads %#02x after driving at %#02x: giving up on the motor\n", fault, amp);
		broken = true;
		return false;
	}
	return true;
}

/* ---- hv_haptic=4: iOS's waveform streamed into the FIFO (its queue and arithmetic: annibale_haptic_stream.inc) ---- */

#include "annibale_haptic_stream.inc"

static LCK_GRP_DECLARE(haptic_lck_grp, "annibale-haptic");
static LCK_SPIN_DECLARE(stream_lock, &haptic_lck_grp);
static struct haptic_stream stream;                     /* everything below it under stream_lock too */
static uint64_t written_frames, wrote_us, rest_until_us;
static bool stop_asked;
static unsigned streams, capped, underruns;
static struct {                                         /* the current stream, for tell(): serve()'s thread only */
	uint64_t played_us;                             /* when its play began */
	uint32_t wrote, took;                           /* its first samples, and what the FIFO said it held then */
	uint32_t fed;                                   /* samples written into the FIFO */
	uint32_t rate_hz;                               /* how fast the FIFO took them while it never ran dry */
	bool dry, writer_stopped;                       /* it ran dry once; its burst ended with iOS no longer writing */
} run;

static uint64_t
now_us(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

/* a word from the shell rather than samples: printable, a newline at most */
static bool
shell_word(const char *word, user_ssize_t length)
{
	for (user_ssize_t i = 0; i < length; i++) {
		if ((word[i] < ' ' || word[i] > '~') && word[i] != '\n') {
			return false;
		}
	}
	return length > 0;
}

/*
 * From the audio server's I/O thread (48 kHz mono samples) or the shell ("0"/"off" stops, "1".."9"
 * plays a click of that many ninths, "t", "c" or "o" one of six): never waits, queues for serve().
 */
static int
haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	if (uio_resid(uio) > 0 && uio_resid(uio) <= 12) {
		char word[16] = { 0 };
		user_ssize_t length = uio_resid(uio);

		if ((error = uiomove(word, (int)length, uio)) != 0) {
			return error;
		}
		lck_spin_lock(&stream_lock);
		wrote_us = now_us();
		if (!shell_word(word, length)) {
			memcpy(samples, word, (size_t)(length & ~(user_ssize_t)1));
			if (wrote_us >= rest_until_us) {
				stream_push_pcm(&stream, samples, (uint32_t)(length / 2));
			}
			written_frames += (uint64_t)length / 2;
		} else if (word[0] == '0' || (word[0] == 'o' && word[1] == 'f')) {
			stop_asked = true;
			stream_flush(&stream);
		} else if (((word[0] >= '1' && word[0] <= '9') || word[0] == 't' || word[0] == 'c' || word[0] == 'o') &&
		    wrote_us >= rest_until_us) {
			stream_push_click(&stream, word[0] >= '1' && word[0] <= '9' ? (uint32_t)(word[0] - '0') : 6);
		}
		lck_spin_unlock(&stream_lock);
		thread_wakeup((event_t)&stream);
		return 0;
	}
	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		lck_spin_lock(&stream_lock);
		wrote_us = now_us();
		if (wrote_us >= rest_until_us) {
			stream_push_pcm(&stream, samples, (uint32_t)(bytes / 2));
		}
		written_frames += (uint64_t)bytes / 2;
		lck_spin_unlock(&stream_lock);
	}
	if (uio_resid(uio) == 1) {
		char c = 0;
		(void)uiomove(&c, 1, uio);
	}
	thread_wakeup((event_t)&stream);
	return error;
}

static int
haptic_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw haptic_cdevsw = {
	.d_open = haptic_open, .d_close = haptic_open, .d_read = eno_rdwrt, .d_write = haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* How many samples the FIFO holds, unplayed (FIFO_REAL_TIME_STS, selected by fifo_start()). */
static bool
fifo_level(uint32_t *filled)
{
	uint8_t data[2] = { 0, 0 };

	if (!hap_read(HAP_DRIVER, HAP_CFG_STATUS_DATA, data, 2)) {
		return false;
	}
	*filled = (uint32_t)(data[0] & HAP_FIFO_FILL_MSB_MASK) << 8 | data[1];
	return true;
}

/*
 * What is queued into the FIFO, as far as it has room and STREAM_FEED_MAX a pass, four samples a
 * write as the vendor writes mid-stream (haptics_update_memory_data); a last partial group is padded
 * with silence once iOS's burst is over. *filled: what the FIFO held before; *wrote: what went in.
 */
static bool
fifo_feed(bool ending, uint32_t *filled, uint32_t *wrote)
{
	int8_t samples[STREAM_FEED_MAX + HAP_FIFO_DIN_NUM] = { 0 };
	uint32_t room, n;

	if (!fifo_level(filled)) {
		return false;
	}
	room = *filled < HAP_FIFO_BYTES ? HAP_FIFO_BYTES - *filled : 0;
	room = room < STREAM_FEED_MAX ? room - room % HAP_FIFO_DIN_NUM : STREAM_FEED_MAX;
	lck_spin_lock(&stream_lock);
	n = stream_queued(&stream) < room ? stream_queued(&stream) : room;
	if (!ending) {
		n -= n % HAP_FIFO_DIN_NUM;
	}
	n = stream_take(&stream, samples, n);
	lck_spin_unlock(&stream_lock);
	*wrote = n + (HAP_FIFO_DIN_NUM - n % HAP_FIFO_DIN_NUM) % HAP_FIFO_DIN_NUM;
	for (uint32_t i = 0; i < n; i += HAP_FIFO_DIN_NUM) {
		const char *problem = spmi_write16(HAP_PATTERN, HAP_PTN_FIFO_DIN, (const uint8_t *)&samples[i], HAP_FIFO_DIN_NUM);

		if (problem != NULL) {
			say("haptic: writing the FIFO gave: %s\n", problem);
			broken = true;
			return false;
		}
	}
	return true;
}

/*
 * A stream begins, the vendor's haptics_set_fifo and haptics_enable_play for a FIFO effect: faults
 * cleared, the FIFO's rate 8 kHz, the RC clock calibrated by hand as the vendor does for kHz rates
 * (with the device tree's lra-f0-cal-count, its count when no f0 is measured), the FIFO flushed, its
 * fill status selected, the first samples in, then the play. What the FIFO says it holds before the
 * play, and how fast it empties after (serve()), go into the stream's line.
 */
static bool
fifo_start(bool ending)
{
	uint8_t rate = 0, cal = 0, back[2] = { 0, 0 }, flush = HAP_MEM_FLUSH_RELOAD;
	const uint8_t count[2] = { RC_CLK_CAL_COUNT >> 8, RC_CLK_CAL_COUNT & 0xff };
	uint32_t filled = 0;

	if (!clear_faults(NULL)) {
		say("haptic: a fault stays set before a stream: giving up on the motor\n");
		broken = true;
		return false;
	}
	if (!hap_read(HAP_PATTERN, HAP_PTN_FIFO_PLAY_RATE, &rate, 1) ||
	    !hap_put(HAP_PATTERN, HAP_PTN_FIFO_PLAY_RATE, (uint8_t)((rate & ~HAP_FIFO_RATE_MASK) | HAP_FIFO_RATE_8KHZ), true)) {
		return false;
	}
	if (spmi_write16(HAP_DRIVER, HAP_CFG_RC_CLK_CAL_COUNT, count, 2) != NULL ||
	    !hap_read(HAP_DRIVER, HAP_CFG_RC_CLK_CAL_COUNT, back, 2) || (back[0] & 0x03) != count[0] || back[1] != count[1]) {
		say("haptic: the RC clock's count %#x read back %#x\n", RC_CLK_CAL_COUNT, (unsigned)(back[0] & 0x03) << 8 | back[1]);
		broken = true;
		return false;
	}
	if (!hap_read(HAP_DRIVER, HAP_CFG_CAL_EN, &cal, 1) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_CAL_EN, (uint8_t)((cal & ~HAP_CAL_RC_CLK_MASK) | HAP_CAL_RC_CLK_MANUAL), true)) {
		return false;
	}
	if (spmi_write16(HAP_PATTERN, HAP_PTN_MEM_OP_ACCESS, &flush, 1) != NULL) {
		say("haptic: flushing the FIFO did not go through\n");
		broken = true;
		return false;
	}
	if (!hap_put(HAP_PATTERN, HAP_PTN_MEM_OP_ACCESS, 0, true) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_MOD_STATUS_XT, HAP_STATUS_FIFO_XT, true) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_MOD_STATUS_SEL, HAP_STATUS_FIFO_SEL, true) ||
	    !fifo_feed(ending, &filled, &run.wrote) || !fifo_level(&run.took)) {
		return false;
	}
	/* SPMI_PLAY as the vendor's haptics_enable_play writes it for a FIFO effect: the source and PLAY_EN */
	if (!hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_PLAY | HAP_SRC_FIFO, true)) {
		return false;
	}
	playing = true;
	run.played_us = now_us();
	run.fed = run.wrote;
	run.rate_hz = 0;
	run.dry = run.writer_stopped = false;
	return true;
}

/*
 * A stream ends, the vendor's haptics_stop_fifo_play: the play off, its brake given the brake
 * pattern's three periods and one more (haptics_wait_brake_complete's margin), the FIFO's rate and
 * the RC clock's calibration back to what every other source uses.
 */
static bool
fifo_stop(void)
{
	uint8_t rate = 0, cal = 0;

	if (!hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_SRC_FIFO, true)) {
		return false;
	}
	playing = false;
	wait_ms(4 * LRA_PERIOD_US / 1000 + 1);
	return hap_read(HAP_PATTERN, HAP_PTN_FIFO_PLAY_RATE, &rate, 1) &&
	       hap_put(HAP_PATTERN, HAP_PTN_FIFO_PLAY_RATE, (uint8_t)((rate & ~HAP_FIFO_RATE_MASK) | HAP_FIFO_RATE_T_LRA), true) &&
	       hap_read(HAP_DRIVER, HAP_CFG_CAL_EN, &cal, 1) &&
	       hap_put(HAP_DRIVER, HAP_CFG_CAL_EN, (uint8_t)((cal & ~HAP_CAL_RC_CLK_MASK) | HAP_CAL_RC_CLK_AUTO), true);
}

/* no fault, or one that clearing clears; otherwise the motor is given up on */
static bool
fault_free(const char *when)
{
	uint8_t fault = 0;

	if (!hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	if (fault == 0 || clear_faults(&fault)) {
		return true;
	}
	say("haptic: the fault register reads %#04x %s: giving up on the motor\n", fault, when);
	broken = true;
	return false;
}

/* what a stream was, for the first TOLD_EVENTS of them */
static void
tell(uint64_t lasted_us, uint64_t waited_us, bool cut)
{
	struct haptic_told told;

	lck_spin_lock(&stream_lock);
	told = stream.told;
	memset(&stream.told, 0, sizeof(stream.told));
	lck_spin_unlock(&stream_lock);
	if (streams <= TOLD_EVENTS || cut) {
		say("haptic: stream %u: %llu ms%s after %llu ms queued, %u bursts%s; iOS %u/32768 -> %u/127 (%u mV), ~%u Hz, "
		    "%u held down, %u dropped; FIFO took %u of %u, emptied at %u Hz; %u underruns\n",
		    streams, lasted_us / 1000, cut ? " CUT" : "", waited_us / 1000, told.bursts,
		    run.writer_stopped ? " (iOS stopped writing)" : "", told.peak_in, told.peak_out, told.peak_out * fifo_vmax_mv / 127,
		    told.voiced ? (told.crossings + told.bursts) * STREAM_RATE_HZ / (2 * told.voiced) : 0, told.limited,
		    told.dropped, run.took, run.wrote, run.rate_hz, underruns);
	}
}

/*
 * The thread's part: a stream starts once STREAM_PREROLL_US of samples is queued (or the burst is
 * over, or has waited that long), is fed as iOS writes, and stops when the FIFO has played out and
 * iOS has nothing more; HAPTIC_MAX_MS of one stream and it is cut, input dropped for as long. iOS
 * writes its actuator every STREAM_CYCLE_US while the device runs; STREAM_IDLE_US without a write
 * and the burst is over (stream_end). An underrun is the FIFO found empty while the burst goes on.
 */
static void
serve(void)
{
	enum { QUIET, PLAYING, RESTING } state = QUIET;
	uint64_t waiting_since = 0, waited = 0, started = 0, looked = 0;
	bool dry = false, writer_stopped = false;
	int major = cdevsw_add(-1, &haptic_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "annibale-haptic") == NULL) {
		say("haptic: /dev/annibale-haptic cannot be made\n");
		return;
	}
	{
		extern void MiniAHSFirmwareReadyNotifierStart(void);
		MiniAHSFirmwareReadyNotifierStart();
	}
	stream_init(&stream, fifo_vmax_mv);
	say("haptic: THE MOTOR PLAYS WHAT IOS PLAYS ON ITS ACTUATOR (/dev/annibale-haptic) from here on, until the run ends: "
	    "8 kHz PCM into the FIFO, full scale %u mV on the strength curve for %u ms of a burst, then held to %u mV\n",
	    fifo_vmax_mv, TRANSIENT_US / 1000, VMAX_MV);
	while (!broken) {
		uint64_t now = now_us();
		uint32_t queued, filled = 0;
		bool burst, stop;

		lck_spin_lock(&stream_lock);
		if (stream.burst && now - wrote_us >= STREAM_IDLE_US) {
			stream_end(&stream);
			writer_stopped = true;
		}
		queued = stream_queued(&stream);
		burst = stream.burst;
		stop = stop_asked;
		stop_asked = false;
		lck_spin_unlock(&stream_lock);

		switch (state) {
		case QUIET:
			waiting_since = queued == 0 ? 0 : waiting_since != 0 ? waiting_since : now;
			if (queued > 0 && (queued >= STREAM_SAMPLES(STREAM_PREROLL_US) || !burst ||
			    now - waiting_since >= STREAM_PREROLL_US)) {
				if (!fifo_start(!burst)) {
					break;
				}
				streams++;
				state = PLAYING;
				waited = now - waiting_since;
				started = looked = now;
				dry = false;
				run.writer_stopped = writer_stopped;
				writer_stopped = false;
			} else if (queued == 0) {
				writer_stopped = false;
			}
			break;
		case PLAYING: {
			uint32_t wrote = 0;

			if (stop) {
				lck_spin_lock(&stream_lock);
				stream_flush(&stream);
				lck_spin_unlock(&stream_lock);
			}
			if (!stop && !fifo_feed(!burst, &filled, &wrote)) {
				break;
			}
			if (filled > 0 && !run.dry && now > run.played_us + 2000) {
				run.rate_hz = (uint32_t)((uint64_t)(run.fed - filled) * 1000000 / (now - run.played_us));
			}
			run.fed += wrote;
			run.dry = run.dry || filled == 0;
			run.writer_stopped = run.writer_stopped || writer_stopped;
			writer_stopped = false;
			if (filled == 0 && burst && !dry) {
				underruns++;
			}
			dry = filled == 0;
			if (stop || (filled == 0 && queued == 0 && !burst) || now - started > HAPTIC_MAX_MS * 1000ull) {
				bool cut = !stop && now - started > HAPTIC_MAX_MS * 1000ull;

				if (!fifo_stop() || !fault_free("after a stream")) {
					break;
				}
				if (cut) {
					capped++;
					lck_spin_lock(&stream_lock);
					stream_flush(&stream);
					rest_until_us = now + HAPTIC_MAX_MS * 1000ull;
					lck_spin_unlock(&stream_lock);
				}
				tell(now - started, waited, cut);
				state = cut ? RESTING : QUIET;
			} else if (now - looked >= 250000) {
				looked = now;
				(void)fault_free("while playing");
			}
			break;
		}
		case RESTING:
			if (now >= rest_until_us) {
				state = QUIET;
			}
			break;
		}
		if (broken) {
			break;
		}
		/* asleep until haptic_write() wakes it, and no longer than a pass while anything is under way */
		if (state == QUIET && queued == 0 && !burst) {
			assert_wait((event_t)&stream, THREAD_INTERRUPTIBLE);
		} else {
			assert_wait_timeout((event_t)&stream, THREAD_INTERRUPTIBLE, state == RESTING ? 50 : 4, NSEC_PER_MSEC);
		}
		lck_spin_lock(&stream_lock);
		stop = stop_asked || (state == QUIET && queued == 0 && !burst && stream.burst);
		lck_spin_unlock(&stream_lock);
		if (stop) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	if (playing) {
		static const uint8_t stop_play = HAP_SRC_FIFO;
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		playing = false;
	}
	say("haptic: the motor is given up on (%u streams played, %u cut at %u ms)\n", streams, capped, HAPTIC_MAX_MS);
}

static void
haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
	arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	if (arb_core == 0 || arb_cnfg == 0 || arb_obsrvr == 0) {
		say("haptic: the arbiter's windows cannot be mapped: nothing is done\n");
		goto done;
	}
	say("haptic: level %u: %s\n", level, level == 1 ? "a look, reading only" : level == 2 ? "the driver configured, nothing played" :
	    level == 3 ? "one direct drive of 30 ms" : "the motor for iOS, its waveform streamed into the FIFO");
	if (!find_peripherals()) {
		goto done;
	}
	show_state("as found");
	if (level >= 2) {
		if (!configure()) {
			goto done;
		}
		show_state("after configuring");
	}
	if (level == 3 && !broken) {
		if (drive((uint8_t)amplitude, 30)) {
			say("haptic: drove the motor at %#04x for 30 ms with no fault reported\n", amplitude);
		}
		show_state("after driving");
	} else if (level == 4 && !broken) {
		serve();
	}
done:
	if (written) {
		static const uint8_t stop_play = HAP_SRC_DIRECT, module_off = 0, boost_off = 0;

		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_EN_CTL, &module_off, 1);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &boost_off, 1);
	}
	say("haptic: done\n");
	thread_terminate(current_thread());
}

void
annibale_haptic_init(void)
{
	thread_t thread;
	int haptic_arg = -1;

	if (!annibale_platform_is_annibale()) {
		return;
	}
	if (PE_parse_boot_argn("hv_haptic", &level, sizeof(level))) {
		if (level <= 0) {
			return;
		}
	} else if (PE_parse_boot_argn("haptic", &haptic_arg, sizeof(haptic_arg))) {
		if (haptic_arg <= 0) {
			return;
		}
		level = haptic_arg >= 4 ? 4 : haptic_arg;
	} else {
		level = 4;
	}
	if (level > 4) {
		level = 4;
	}
	PE_parse_boot_argn("haptic_amp", &amplitude, sizeof(amplitude));
	if (amplitude > 0xff) {
		amplitude = 0x60;
	}
	/* the FIFO's full scale, between the device tree's vmax-mv and custom_vmax_mv, in VMAX's steps */
	PE_parse_boot_argn("haptic_vmax_mv", &fifo_vmax_mv, sizeof(fifo_vmax_mv));
	fifo_vmax_mv = fifo_vmax_mv < VMAX_MV ? VMAX_MV : fifo_vmax_mv > CUSTOM_VMAX_MV ? CUSTOM_VMAX_MV : fifo_vmax_mv;
	fifo_vmax_mv -= fifo_vmax_mv % VMAX_STEP_MV;
	if (kernel_thread_start(haptic_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* At the run's end and on a panic's way out: the driver module disabled, the motor silent. */
void
annibale_haptic_quiesce(void)
{
	if (written) {
		static const uint8_t stop_play = HAP_SRC_DIRECT, module_off = 0, boost_off = 0;

		leaving = true;
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_EN_CTL, &module_off, 1);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &boost_off, 1);
		if (level == 4) {
			say("haptic: at the run's end: %u streams played (%u cut at %u ms, %u underruns), from %llu frames iOS wrote; "
			    "the driver module and boost converter are disabled\n", streams, capped, HAPTIC_MAX_MS, underruns,
			    written_frames);
		}
	}
}
