/*
 * The power-on log of the PMK8550 (SID 0, the always-on PMIC), read once at boot and printed per
 * power cycle: which reset or fault ended the cycle before this boot, and what switched the
 * phone on again. Boot-arg pon_log=0 skips it.
 *
 * Where the reasons are: the power-on block of this generation (pon_hlos@1300 subtype 0x09,
 * pon_pbs@800 subtype 0x08) has no PON/POFF/FAULT reason registers; qpnp-power-on.c
 * qpnp_pon_read_hardware_info() stops before reading them for PON_GEN3. The PMIC's PBS firmware
 * appends every power-on, reset and fault to a FIFO in SDAM instead, which
 * drivers/soc/qcom/pmic-pon-log.c decodes (both files: MiCode annibale-w-oss). The device tree's
 * pmic-pon-log node names nvmem <0x677 0x678>, sdam@7400 and sdam@7500 of qcom,pmk8550@0
 * (docs/analysis/data/annibale.fdt): ppid 0x074 and 0x075.
 *
 * FIFO layout (pmic-pon-log.c): in the first SDAM, 0x45 holds the number of SDAMs minus one, 0x46
 * the address after the newest byte and 0x47 the SDAM that address is in; the data runs from 0x4b
 * to 0xbf of each SDAM, four bytes an entry (state, event, data1, data0), oldest overwritten first.
 * The SDAM's own capacity is register 0x44, in 32-byte units from 0x40 (qcom-spmi-sdam.c).
 * PS_HOLD's reset type sits at 0x52/0x53 of the gen3 HLOS block (qpnp-power-on.c
 * QPNP_PON_PS_HOLD_RST_CTL/CTL2).
 *
 * Nothing is written: the log belongs to the PMIC firmware and stays as it is for the next reader.
 * Included by annibale_buttons.c for its v7 channel lookup and locked reads.
 */

#define SDAM_MEM_START          0x40
#define SDAM_SIZE_REG           0x44            /* capacity in units of 32 bytes */
#define SDAM_WINDOW             (PON_LOG_FIFO_END + 1 - SDAM_MEM_START)
#define PON_LOG_SDAM_COUNT      0x45
#define PON_LOG_PUSH_PTR        0x46
#define PON_LOG_PUSH_SDAM       0x47
#define PON_LOG_FIFO_START      0x4b
#define PON_LOG_FIFO_END        0xbf
#define PON_LOG_FIFO_SIZE       (PON_LOG_FIFO_END - PON_LOG_FIFO_START + 1)
#define PON_LOG_SDAMS           2               /* the device tree's two nvmem handles */
#define PON_LOG_ENTRY_SIZE      4
#define PON_LOG_MAX_ENTRIES     (PON_LOG_FIFO_SIZE * PON_LOG_SDAMS / PON_LOG_ENTRY_SIZE)
#define PON_LOG_RAW_PER_LINE    24
#define SPMI_READ_MAX           8

#define PON_HLOS_TYPE                   0x04    /* type, then subtype */
#define PON_HLOS_PS_HOLD_RST_CTL        0x52    /* [3:0] reset type */
#define PON_HLOS_PS_HOLD_RST_CTL2       0x53    /* [7] enabled */

/* pmic-pon-log.c enum pmic_pon_event */
#define PON_EV_PON_TRIGGER      0x01
#define PON_EV_RESET_TRIGGER    0x06
#define PON_EV_RESET_TYPE       0x07
#define PON_EV_WARM_RESET_COUNT 0x08
#define PON_EV_FAULT_REASON_1_2 0x09
#define PON_EV_FAULT_REASON_3   0x0a
#define PON_EV_PBS_PC_AT_FAULT  0x0b
#define PON_EV_FUNDAMENTAL      0x0c
#define PON_EV_PON_SUCCESS      0x0e
#define PON_EV_SID1_FAULT       0x10
#define PON_EV_SID13_FAULT      0x1c
#define PON_EV_VREG_CHECK       0x20

struct pon_entry {
	uint8_t state, event, data1, data0;
};

struct pon_code {
	uint16_t code;
	const char *label;
};

/* pmic-pon-log.c: SID << 12 | PID << 4 | IRQ, PID 0x08 being pon_pbs@800 */
static const struct pon_code pon_on_triggers[] = {
	{ 0x0084, "PS_HOLD" }, { 0x0085, "HARD_RESET" }, { 0x0086, "RESIN_N" }, { 0x0087, "KPDPWR_N" },
	{ 0x0202, "USB_CHARGER" }, { 0x0621, "RTC_ALARM" }, { 0x0640, "SMPL" }, { 0x18a0, "USB_CHARGER" },
	{ 0x18c0, "PMIC_SID1_GPIO5" }, { 0x2763, "USB_CHARGER" }, { 0x31c2, "USB_CHARGER" },
	{ 0x71c2, "USB_CHARGER" }, { 0x8732, "USB_CHARGER" },
};
static const struct pon_code pon_reset_triggers[] = {
	{ 0x0080, "KPDPWR_N_S2" }, { 0x0081, "RESIN_N_S2" }, { 0x0082, "KPDPWR_N_AND_RESIN_N_S2" },
	{ 0x0083, "PMIC_WATCHDOG_S2" }, { 0x0084, "PS_HOLD" }, { 0x0085, "SW_RESET" },
	{ 0x0086, "RESIN_N_DEBOUNCE" }, { 0x0087, "KPDPWR_N_DEBOUNCE" }, { 0x21e3, "PMIC_SID2_BCL_ALARM" },
	{ 0x31f5, "PMIC_SID3_BCL_ALARM" }, { 0x11d0, "PMIC_SID1_OCP" }, { 0x21d0, "PMIC_SID2_OCP" },
	{ 0x41d0, "PMIC_SID4_OCP" }, { 0x51d0, "PMIC_SID5_OCP" },
};
static const char *const pon_states[8] = {
	"FAULT", "PON", "POFF", "ON", "RESET", "OFF", "FAULT", "WARM_RESET",
};
static const char *const pon_reset_types[8] = {
	[1] = "WARM_RESET", [4] = "SHUTDOWN", [7] = "HARD_RESET",
};
static const char *const pon_fault1[8] = {
	"GP_FAULT0", "GP_FAULT1", "GP_FAULT2", "GP_FAULT3", "MBG_FAULT", "OVLO", "UVLO", "AVDD_RB",
};
static const char *const pon_fault2[8] = {
	"UNKNOWN(0)", "UNKNOWN(1)", "PMIC_RB", "FAULT_N", "FAULT_WATCHDOG", "PBS_NACK", "RESTART_PON",
	"OVERTEMP_STAGE3",
};
static const char *const pon_fault3[8] = {
	"GP_FAULT4", "GP_FAULT5", "GP_FAULT6", "GP_FAULT7", "GP_FAULT8", "GP_FAULT9", "GP_FAULT10", "GP_FAULT11",
};
static const char *const pon_s3_reset[8] = {
	"UNKNOWN(0)", "UNKNOWN(1)", "UNKNOWN(2)", "UNKNOWN(3)", "FAULT_N", "FAULT_WATCHDOG", "PBS_NACK",
	"KPDPWR_AND/OR_RESIN",
};
static const char *const pon_pbl_status[8] = {
	"UNKNOWN(0)", "UNKNOWN(1)", "UNKNOWN(2)", "UNKNOWN(3)", "UNKNOWN(4)", "UNKNOWN(5)", "XVDD", "DVDD",
};

static const char *
pon_state(uint8_t state)
{
	return state < 8 ? pon_states[state] : "UNKNOWN";
}

static void pon_put(char *line, size_t size, size_t *at, const char *format, ...) __printflike(4, 5);

static void
pon_put(char *line, size_t size, size_t *at, const char *format, ...)
{
	va_list list;
	int n;

	if (*at + 1 >= size) {
		return;
	}
	va_start(list, format);
	n = vsnprintf(line + *at, size - *at, format, list);
	va_end(list);
	if (n > 0) {
		*at = *at + (size_t)n < size ? *at + (size_t)n : size - 1;
	}
}

static void
pon_put_bits(char *line, size_t size, size_t *at, uint8_t bits, const char *const names[8])
{
	const char *separator = "";

	if (bits == 0) {
		pon_put(line, size, at, "none");
		return;
	}
	for (unsigned i = 0; i < 8; i++) {
		if (bits & (1u << i)) {
			pon_put(line, size, at, "%s%s", separator, names[i]);
			separator = ",";
		}
	}
}

static void
pon_put_code(char *line, size_t size, size_t *at, const struct pon_entry *e, const struct pon_code *codes,
    unsigned count)
{
	uint16_t code = (uint16_t)(e->data1 << 8 | e->data0);

	for (unsigned i = 0; i < count; i++) {
		if (codes[i].code == code) {
			pon_put(line, size, at, "%s", codes[i].label);
			return;
		}
	}
	pon_put(line, size, at, "SID%u/PID%#x/IRQ%u", e->data1 >> 4, (code >> 4) & 0xff, e->data0 & 7);
}

/* One power cycle: from the entry after the previous PON success through this one's. */
static void
pon_log_cycle(const struct pon_entry *e, unsigned count, const char *label)
{
	char line[360];
	size_t at = 0;
	bool any = false;

	pon_put(line, sizeof(line), &at, "pmic-pon: %s:", label);
	for (unsigned i = 0; i < count; i++) {
		if (e[i].event == PON_EV_RESET_TRIGGER) {
			pon_put(line, sizeof(line), &at, " reset ");
			pon_put_code(line, sizeof(line), &at, &e[i], pon_reset_triggers,
			    sizeof(pon_reset_triggers) / sizeof(pon_reset_triggers[0]));
			pon_put(line, sizeof(line), &at, "@%s", pon_state(e[i].state));
			any = true;
		} else if (e[i].event == PON_EV_RESET_TYPE) {
			const char *type = e[i].data0 < 8 ? pon_reset_types[e[i].data0] : NULL;
			if (type != NULL) {
				pon_put(line, sizeof(line), &at, " type %s", type);
			} else {
				pon_put(line, sizeof(line), &at, " type UNKNOWN(%u)", e[i].data0);
			}
		}
	}
	if (!any) {
		pon_put(line, sizeof(line), &at, " reset none");
	}
	any = false;
	for (unsigned i = 0; i < count; i++) {
		uint8_t ev = e[i].event;

		if ((ev == PON_EV_FAULT_REASON_1_2 || (ev >= PON_EV_SID1_FAULT && ev <= PON_EV_SID13_FAULT)) &&
		    (e[i].data0 || e[i].data1)) {
			pon_put(line, sizeof(line), &at, " fault SID%u", ev == PON_EV_FAULT_REASON_1_2 ? 0 : ev - PON_EV_SID1_FAULT + 1);
			if (e[i].data0) {
				pon_put(line, sizeof(line), &at, " r1=");
				pon_put_bits(line, sizeof(line), &at, e[i].data0, pon_fault1);
			}
			if (e[i].data1) {
				pon_put(line, sizeof(line), &at, " r2=");
				pon_put_bits(line, sizeof(line), &at, e[i].data1, pon_fault2);
			}
			pon_put(line, sizeof(line), &at, "@%s", pon_state(e[i].state));
			any = true;
		} else if (ev == PON_EV_FAULT_REASON_3 && e[i].data0) {
			pon_put(line, sizeof(line), &at, " fault SID0 r3=");
			pon_put_bits(line, sizeof(line), &at, e[i].data0, pon_fault3);
			any = true;
		} else if (ev == PON_EV_PBS_PC_AT_FAULT) {
			pon_put(line, sizeof(line), &at, " fault-pbs-pc %#x", e[i].data1 << 8 | e[i].data0);
			any = true;
		} else if (ev == PON_EV_VREG_CHECK && (e[i].data0 || e[i].data1)) {
			pon_put(line, sizeof(line), &at, " fault VREG");
			any = true;
		}
	}
	if (!any) {
		pon_put(line, sizeof(line), &at, " fault none");
	}
	for (unsigned i = 0; i < count; i++) {
		if (e[i].event == PON_EV_FUNDAMENTAL) {
			pon_put(line, sizeof(line), &at, " fundamental pbl=");
			pon_put_bits(line, sizeof(line), &at, e[i].data1, pon_pbl_status);
			pon_put(line, sizeof(line), &at, " s3=");
			pon_put_bits(line, sizeof(line), &at, e[i].data0, pon_s3_reset);
		}
	}
	any = false;
	for (unsigned i = 0; i < count; i++) {
		if (e[i].event == PON_EV_PON_TRIGGER) {
			pon_put(line, sizeof(line), &at, " pon ");
			pon_put_code(line, sizeof(line), &at, &e[i], pon_on_triggers,
			    sizeof(pon_on_triggers) / sizeof(pon_on_triggers[0]));
			any = true;
		}
	}
	if (!any) {
		pon_put(line, sizeof(line), &at, " pon none");
	}
	for (unsigned i = 0; i < count; i++) {
		if (e[i].event == PON_EV_WARM_RESET_COUNT) {
			pon_put(line, sizeof(line), &at, " warm-count %u", e[i].data1 << 8 | e[i].data0);
		}
	}
	printf("%s\n", line);

	/* the entries as stored (state:event:data1data0), for decoding against a newer table */
	for (unsigned first = 0; first < count; first += PON_LOG_RAW_PER_LINE) {
		at = 0;
		pon_put(line, sizeof(line), &at, "pmic-pon: %s raw:", label);
		for (unsigned i = first; i < count && i < first + PON_LOG_RAW_PER_LINE; i++) {
			pon_put(line, sizeof(line), &at, " %02x:%02x:%02x%02x", e[i].state, e[i].event, e[i].data1, e[i].data0);
		}
		printf("%s\n", line);
	}
}

/*
 * The entries oldest first, as pmic-pon-log.c pmic_pon_log_parse() orders them: from the push
 * pointer back by a full FIFO of entries, skipping all-zero (never written) ones. `window` holds
 * registers 0x40..0xbf of each SDAM.
 */
static const char *
pon_log_entries(uint8_t window[PON_LOG_SDAMS][SDAM_WINDOW], unsigned sdams, struct pon_entry *entries,
    unsigned *count, bool *full)
{
	unsigned end_addr = window[0][PON_LOG_PUSH_PTR - SDAM_MEM_START];
	unsigned end_sdam = window[0][PON_LOG_PUSH_SDAM - SDAM_MEM_START];
	unsigned fifo_bytes = PON_LOG_FIFO_SIZE * sdams, max = fifo_bytes / PON_LOG_ENTRY_SIZE, start;

	if (end_addr < PON_LOG_FIFO_START || end_addr > PON_LOG_FIFO_END) {
		return "push pointer outside the FIFO";
	}
	if (end_sdam >= sdams) {
		return "push SDAM index beyond the log's SDAMs";
	}
	start = (end_sdam * PON_LOG_FIFO_SIZE + end_addr - PON_LOG_FIFO_START + fifo_bytes - max * PON_LOG_ENTRY_SIZE) % fifo_bytes;
	*count = 0;
	*full = true;
	for (unsigned n = 0; n < max; n++) {
		uint8_t b[PON_LOG_ENTRY_SIZE];

		for (unsigned k = 0; k < PON_LOG_ENTRY_SIZE; k++) {
			unsigned index = (start + n * PON_LOG_ENTRY_SIZE + k) % fifo_bytes;
			b[k] = window[index / PON_LOG_FIFO_SIZE][PON_LOG_FIFO_START - SDAM_MEM_START + index % PON_LOG_FIFO_SIZE];
		}
		if (!(b[0] | b[1] | b[2] | b[3])) {
			*full = false;
			continue;
		}
		entries[(*count)++] = (struct pon_entry){ b[0], b[1], b[2], b[3] };
	}
	return NULL;
}

static const char *
pon_sdam_window(struct peripheral *p, uint32_t channels, uint8_t window[SDAM_WINDOW])
{
	const char *problem;

	find_channel(p, channels);
	if (!p->found || !p->exact) {
		return "no arbiter channel with that exact ppid";
	}
	for (unsigned reg = SDAM_MEM_START; reg < SDAM_MEM_START + SDAM_WINDOW; reg += SPMI_READ_MAX) {
		problem = spmi_read(p, (uint8_t)reg, &window[reg - SDAM_MEM_START], SPMI_READ_MAX);
		if (problem != NULL) {
			return problem;
		}
	}
	/* qcom-spmi-sdam.c: the readable range ends at 0x40 + 32 * size - 1 */
	if (SDAM_MEM_START + 32u * window[SDAM_SIZE_REG - SDAM_MEM_START] <= PON_LOG_FIFO_END) {
		return "SDAM capacity ends before the FIFO does";
	}
	return NULL;
}

void annibale_pon_log(void);

void
annibale_pon_log(void)
{
	struct peripheral sdam[PON_LOG_SDAMS] = {
		{ .name = "PMK8550 PON log SDAM 0x7400", .ppid = 0x074, .function = 0x74 },
		{ .name = "PMK8550 PON log SDAM 0x7500", .ppid = 0x075, .function = 0x75 },
	};
	struct peripheral hlos = { .name = "PMK8550 pon_hlos", .ppid = 0x013, .function = 0x13 };
	uint8_t window[PON_LOG_SDAMS][SDAM_WINDOW], id[2], ps_hold[2];
	struct pon_entry entries[PON_LOG_MAX_ENTRIES];
	uint32_t enabled = 1, arb_version, channels;
	unsigned sdams, count = 0, cycles = 0, seen = 0, begin = 0;
	const char *problem = NULL;
	char label[40];
	bool full = false;

	PE_parse_boot_argn("pon_log", &enabled, sizeof(enabled));
	if (!enabled || !annibale_platform_is_annibale()) {
		return;
	}
	if (arb_core == 0) {
		arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
		arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
		arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	}
	if (!arb_core || !arb_cnfg || !arb_obsrvr) {
		problem = "arbiter mapping failed";
		goto out;
	}
	arb_version = rd(arb_core + ARB_VERSION);
	channels = rd(arb_core + ARB_FEATURES) & 0x7ff;
	if (arb_version < ARB_VERSION_7 || arb_version >= 0x80000000u || !channels || channels > APID_MAX) {
		problem = "not a v7 arbiter layout";
		goto out;
	}

	/* identity and PS_HOLD reset setup of the HLOS half; the log is read even if this fails */
	find_channel(&hlos, channels);
	if (hlos.found && hlos.exact && spmi_read(&hlos, PON_HLOS_TYPE, id, 2) == NULL &&
	    spmi_read(&hlos, PON_HLOS_PS_HOLD_RST_CTL, ps_hold, 2) == NULL) {
		unsigned type = ps_hold[0] & 0xf;
		const char *name = type < 8 ? pon_reset_types[type] : NULL;

		printf("pmic-pon: PMK8550 pon_hlos type %#x subtype %#x; PS_HOLD reset type %u (%s), %s\n", id[0], id[1],
		    type, name != NULL ? name : "UNKNOWN", (ps_hold[1] & 0x80) ? "enabled" : "disabled");
	} else {
		printf("pmic-pon: PMK8550 pon_hlos (ppid 0x013) not readable\n");
	}

	problem = pon_sdam_window(&sdam[0], channels, window[0]);
	if (problem != NULL) {
		goto out;
	}
	sdams = window[0][PON_LOG_SDAM_COUNT - SDAM_MEM_START] + 1u;
	if (sdams > PON_LOG_SDAMS) {
		problem = "log spans more SDAMs than the device tree names";
		goto out;
	}
	if (sdams > 1) {
		problem = pon_sdam_window(&sdam[1], channels, window[1]);
		if (problem != NULL) {
			goto out;
		}
	}
	problem = pon_log_entries(window, sdams, entries, &count, &full);
	if (problem != NULL) {
		goto out;
	}
	for (unsigned i = 0; i < count; i++) {
		cycles += entries[i].event == PON_EV_PON_SUCCESS;
	}
	printf("pmic-pon: log of %u SDAM(s), push %#x in SDAM %u, %u entries%s, %u power-ons; newest last\n", sdams,
	    window[0][PON_LOG_PUSH_PTR - SDAM_MEM_START], window[0][PON_LOG_PUSH_SDAM - SDAM_MEM_START], count,
	    full ? " (FIFO full: the oldest cycle may be cut)" : "", cycles);
	for (unsigned i = 0; i < count; i++) {
		if (entries[i].event != PON_EV_PON_SUCCESS) {
			continue;
		}
		seen++;
		if (seen == cycles) {
			snprintf(label, sizeof(label), "this boot");
		} else {
			snprintf(label, sizeof(label), "boot -%u", cycles - seen);
		}
		pon_log_cycle(&entries[begin], i + 1 - begin, label);
		begin = i + 1;
	}
	if (begin < count) {
		pon_log_cycle(&entries[begin], count - begin, cycles ? "after this boot's power-on" : "no power-on in the log");
	}
out:
	if (problem != NULL) {
		printf("pmic-pon: power-on log not read: %s; boot continues\n", problem);
	}
}
