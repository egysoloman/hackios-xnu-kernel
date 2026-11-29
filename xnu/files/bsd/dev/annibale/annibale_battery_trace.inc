/*
 * Included by annibale_battery.c. kern.annibale.battery_trace: each battery sample appended as one
 * line to TRACE_PATH on the Data volume, so that a cable pulled while no host is connected, or a
 * reboot, loses nothing. Off unless boot-arg battery_trace=1 or "sysctl kern.annibale.battery_trace=1"
 * (annsh); writing 1 starts a session, a header and then one line a sample, 0 ends it. A session
 * also ends after TRACE_LINES lines, four hours of samples. tools/k90auto/fetch.py reads the file.
 * While a session runs, every sample also asks the DSP for all the MCA properties in mca_kept.
 *
 * The header lists every peripheral of SPMI slave 7 (PMIH010X) as pPPID/CHANNEL/OWNER=TYPE.SUBTYPE.
 * A sample line holds the inputs of the decision in sample() as they were read:
 *   t utc         seconds since boot, calendar seconds
 *   soc rm fcc    BQ27Z561 RelativeStateOfCharge %, RemainingCapacity and FullChargeCapacity mAh
 *   mv ma         Voltage mV, Current mA
 *   avg bs cv cc  AverageCurrent mA, BatteryStatus (FC bit 5, DSG bit 6), ChargingVoltage mV and
 *                 ChargingCurrent mA (what the gauge asks the charger for); absent when not read
 *   shown ext st  the published percentage, external supply, POWER_SUPPLY_STATUS
 *   vbus          2 when this sample's VBUS answer took part in the decision, 1 an earlier one within
 *                 MCA_RECENT_NS, 0 none
 *   dctl dsts     DWC3 DCTL and DSTS
 *   pPPID=        registers 0x06..0x0b, 0x10 and 0x46 of PMIH010X 0x726, CHGR by piano_mca.c's charge
 *                 enable at 0x2646 (0x06 the charger state); "--" for a failed read
 *   PROP=V/R/MS   each kept MCA property's last read: value, result, age in ms (of 21011 the first
 *                 PDO's current in mA)
 *   wPROP=V/R     the last write to that property: the value sent, the DSP's result
 *   ffff taken    since boot: gauge words read as 0xffff and read again, and line changes that found a
 *                 gauge pin switched to another function (gauge_word(), line())
 *   refused       requests the DSP channel refused since boot
 *   notify        DSP notifications since boot and the last one's notification (annibale_pmic_glink_rx())
 */
#define TRACE_PATH              "/private/var/root/battery-trace.log"
#define TRACE_LINES             2880
#define TRACE_REGISTERS         4
#define TRACE_HEADER_SIZE       (16 * 1024)

static const uint8_t trace_registers[TRACE_REGISTERS] = {0x0a, 0x14, 0x30, 0x32};
static int battery_trace;               /* 1 while a session runs */
static bool trace_starting;             /* the session's header is still to be written */
static unsigned trace_lines;
static uint32_t trace_refused;
static bool trace_said;

SYSCTL_DECL(_kern_annibale);

static int
battery_trace_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int value = battery_trace, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error == 0 && changed) {
		if (value == 0 && battery_trace) {
			printf("battery: trace stopped after %u lines\n", trace_lines);
		}
		trace_starting = value != 0;
		battery_trace = value != 0;
	}
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, battery_trace, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, battery_trace_sysctl, "I", "1: append every battery sample to " TRACE_PATH ", 0: stop");

static void
battery_trace_boot(void)
{
	uint32_t on = 0;

	if (PE_parse_boot_argn("battery_trace", &on, sizeof(on)) && on != 0) {
		trace_starting = true;
		battery_trace = 1;
	}
}

static bool
trace_append(const char *text, size_t length)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int resid = 0;
	int error = vnode_open(TRACE_PATH, FWRITE | O_CREAT, 0644, 0, &vp, ctx);

	if (error == 0) {
		error = vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)text, (int)length, 0, UIO_SYSSPACE,
		    IO_APPEND | IO_SYNC, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
		(void)vnode_close(vp, FWASWRITTEN, ctx);
	}
	if (error != 0 && !trace_said) {
		trace_said = true;
		printf("battery: trace cannot write %s (error %d), trying again every sample\n", TRACE_PATH, error);
	}
	return error == 0 && resid == 0;
}

static bool
trace_header(void)
{
	char *text = kalloc_data(TRACE_HEADER_SIZE, Z_WAITOK);
	size_t used = 0;
	clock_sec_t secs = 0;
	clock_usec_t usecs = 0;
	uint32_t channels = 0;
	bool written;

	if (text == NULL) {
		return false;
	}
	clock_get_calendar_microtime(&secs, &usecs);
	used += scnprintf(text + used, TRACE_HEADER_SIZE - used, "battery-trace start utc=%lu slave 7:",
	    (unsigned long)secs);
	if (arb_core != 0 && arb_cnfg != 0 && arb_obsrvr != 0) {
		channels = *(volatile uint32_t *)(arb_core + 4) & 0x7ff;
	}
	for (uint32_t n = 0; n < channels && n < APID_MAX; n++) {
		uint32_t map = *(volatile uint32_t *)(arb_core + APID_MAP(n));
		uint16_t ppid = (map >> 8) & 0xfff;
		uint32_t owner = *(volatile uint32_t *)(arb_cnfg + APID_OWNER(n)) & 7;
		struct spmi_peripheral peripheral = {
			.found = true, .chnl_rd = arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * n
		};
		uint8_t type = 0, subtype = 0;

		if (map == 0 || ((ppid >> 8) & 0x0f) != 7) {
			continue;
		}
		if (spmi_read_reg(&peripheral, 0x04, &type) && spmi_read_reg(&peripheral, 0x05, &subtype)) {
			used += scnprintf(text + used, TRACE_HEADER_SIZE - used, " p%03x/%u/%u=%02x.%02x",
			    ppid, n, owner, type, subtype);
		} else {
			used += scnprintf(text + used, TRACE_HEADER_SIZE - used, " p%03x/%u/%u=--", ppid, n, owner);
		}
	}
	used += scnprintf(text + used, TRACE_HEADER_SIZE - used, "\n");
	written = trace_append(text, used);
	kfree_data(text, TRACE_HEADER_SIZE);
	return written;
}

static size_t
trace_spmi(char *line, size_t size, size_t used, struct spmi_peripheral *mod)
{
	static const uint8_t registers[] = {0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x10, 0x46};

	if (!mod->found) {
		return used;
	}
	used += scnprintf(line + used, size - used, " p%03x=", mod->ppid);
	for (unsigned i = 0; i < sizeof(registers); i++) {
		uint8_t value = 0;

		if (spmi_read_reg(mod, registers[i], &value)) {
			used += scnprintf(line + used, size - used, "%02x", value);
		} else {
			used += scnprintf(line + used, size - used, "--");
		}
	}
	return used;
}

/* VALUES are sample()'s registers, TRACED trace_registers or NULL when they were not read. */
static void
battery_trace_sample(const uint16_t *values, const uint16_t *traced, const struct annibale_battery_state *state,
    int vbus, uint32_t dctl, uint32_t dsts)
{
	char line[1536];
	size_t used = 0;
	struct mca_answer mca[MCA_KEPT];
	uint64_t now, ns = 0;
	uint32_t notices, notice_id;
	clock_sec_t secs = 0;
	clock_usec_t usecs = 0;

	if (!battery_trace) {
		return;
	}
	if (trace_starting) {
		if (!trace_header()) {
			return;
		}
		trace_starting = false;
		trace_lines = 0;
		printf("battery: trace started, appending to %s\n", TRACE_PATH);
	}
	clock_get_calendar_microtime(&secs, &usecs);
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	used += scnprintf(line + used, sizeof(line) - used, "t=%llu.%03llu utc=%lu soc=%u rm=%u fcc=%u mv=%u ma=%d",
	    ns / NSEC_PER_SEC, ns / NSEC_PER_MSEC % 1000, (unsigned long)secs, values[0], values[4], values[5],
	    values[1], (int16_t)values[2]);
	if (traced != NULL) {
		used += scnprintf(line + used, sizeof(line) - used, " avg=%d bs=%#06x cv=%u cc=%u",
		    (int16_t)traced[1], traced[0], traced[2], traced[3]);
	}
	used += scnprintf(line + used, sizeof(line) - used, " shown=%d ext=%d st=%d vbus=%d dctl=%#010x dsts=%#010x",
	    (state->percent_hundredths + 50) / 100, state->external, state->status, vbus, dctl, dsts);
	used = trace_spmi(line, sizeof(line), used, &chgr_mod);
	lck_mtx_lock(&pmic_glink_lock);
	memcpy(mca, pmic_glink_state.mca, sizeof(mca));
	notices = pmic_glink_state.notices;
	notice_id = pmic_glink_state.notice_id;
	now = mach_absolute_time();
	lck_mtx_unlock(&pmic_glink_lock);
	for (unsigned i = 0; i < MCA_KEPT; i++) {
		if (mca[i].at != 0) {
			absolutetime_to_nanoseconds(now - mca[i].at, &ns);
			used += scnprintf(line + used, sizeof(line) - used, " %x=%d/%u/%llu", mca_kept[i], mca[i].value,
			    mca[i].result, ns / NSEC_PER_MSEC);
		}
		if (mca[i].written_at != 0) {
			used += scnprintf(line + used, sizeof(line) - used, " w%x=%u/%u", mca_kept[i], mca[i].sent,
			    mca[i].written);
		}
	}
	used += scnprintf(line + used, sizeof(line) - used, " ffff=%u taken=%u refused=%u notify=%u/%u\n", gauge_ffff,
	    pins_taken, trace_refused, notices, notice_id);
	if (trace_append(line, used) && ++trace_lines >= TRACE_LINES) {
		battery_trace = 0;
		printf("battery: trace ended after %u lines\n", trace_lines);
	}
}
