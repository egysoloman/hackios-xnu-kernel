#!/usr/bin/env python3
"""Compile battery sampling/publication and check temperature, failures, recovery and the charger state."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BATTERY = "xnu/files/bsd/dev/annibale/annibale_battery.c"
STATE = "xnu/files/bsd/dev/annibale/annibale_battery_state.c"
IOKIT = "xnu/files/iokit/Kernel/AnnibaleBattery.cpp"
CASES = 35


def function(source, name):
    match = re.search(r"^" + re.escape(name) + r"\(", source, re.M)
    start = match.start()
    opening = source.index("{", start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def source(path, revision):
    if revision:
        return subprocess.check_output(["git", "-C", str(ROOT), "show", f"{revision}:{path}"], text=True)
    return (ROOT / path).read_text()


def build(revision):
    battery = source(BATTERY, revision)
    state = source(STATE, revision)
    iokit = source(IOKIT, revision)
    header = (ROOT / "xnu/files/bsd/sys/annibale_input.h").read_text()
    struct = re.search(r"struct annibale_battery_state \{.*?\n\};", header, re.S).group()
    globals_ = re.findall(r"^static (?:int|uint64_t) battery_.*?;", state, re.M)
    defines = re.findall(r"^#define (?:MCA_PROP_|BATTMGR_|MCA_RECENT_NS|MCA_POLLED|VBUS_PRESENT_UV|SHOWN_|CHARGE_|"
                         r"GAUGE_MAH_MAX)\w*.*$", battery, re.M)
    mca = [re.search(pattern, battery, re.S | re.M).group() for pattern in (
        r"^struct pmic_mca_request \{.*?\};", r"^enum \{\n\tMCA_VBUS.*?\};",
        r"^static const uint32_t mca_kept\[MCA_KEPT\] = \{.*?\};", r"^enum chgr_state \{.*?\};",
        r"^struct mca_answer \{.*?\};", r"^struct charge_limits \{.*?\};",
        r"^static struct \{\n\tbool     applied_set;.*?\} pmic_glink_state;",
        r"^struct charge_band \{.*?\};", r"^static const struct charge_band charge_bands\[\] = \{.*?\};")]
    code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <map>
#include <vector>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/IOCFUnserialize.h>
''' + struct + r'''
static std::map<std::string, uint32_t> properties;
static std::map<std::string, bool> flags;
struct OSObject { virtual ~OSObject() {} void release() const { delete this; } };
struct OSSymbol : OSObject {
    std::string value;
    static OSSymbol *withCString(const char *s) { auto p = new OSSymbol; p->value = s; return p; }
};
struct OSNumber : OSObject {
    uint32_t value;
    static OSNumber *withNumber(unsigned long long n, unsigned bits) {
        assert(bits == 32); auto p = new OSNumber; p->value = (uint32_t)n; return p;
    }
};
struct OSData : OSObject {
    std::vector<uint8_t> bytes;
    static OSData *withBytes(const void *b, unsigned len) {
        auto p = new OSData;
        if (b && len) {
            const uint8_t *u = (const uint8_t *)b;
            p->bytes.assign(u, u + len);
        }
        return p;
    }
};
struct OSDictionary : OSObject {
    std::map<std::string, uint32_t> numbers;
    std::map<std::string, std::vector<uint8_t>> datas;
    std::map<std::string, OSDictionary> children;
    static OSDictionary *withCapacity(unsigned) { return new OSDictionary; }
    void setObject(const char *k, OSObject *v) {
        if (auto *n = dynamic_cast<OSNumber *>(v)) {
            numbers[k] = n->value;
        } else if (auto *data = dynamic_cast<OSData *>(v)) {
            datas[k] = data->bytes;
        } else if (auto *d = dynamic_cast<OSDictionary *>(v)) {
            children[k] = *d;
        }
    }
    size_t count() const { return numbers.size() + datas.size() + children.size(); }
};
static std::map<std::string, OSDictionary> dict_properties;
static OSObject false_object, true_object;
#define kOSBooleanFalse (&false_object)
#define kOSBooleanTrue (&true_object)
#define OSSafeReleaseNULL(p) do { if (p) { (p)->release(); (p) = nullptr; } } while (0)
#define kIOPMPSAdapterDetailsWattsKey "Watts"
#define kIOPMPSAdapterDetailsAmperageKey "Amperage"
#define kIOPMPSAdapterDetailsVoltage "Voltage"
#define kIOPMPSAdapterDetailsFamilyKey "Family"
#define kIOPMPSAdapterDetailsKey "AdapterDetails"
class AnnibaleBattery {
public:
    void number(const char *, long long);
    void dicts(int32_t);
    void placeholders(void);
    void report(const annibale_battery_state *);
    void flag(const char *key, bool value) { flags[key] = value; }
    void object(const char *key, OSObject *value) {
        if (auto *d = dynamic_cast<OSDictionary *>(value)) {
            dict_properties[key] = *d;
        }
    }
    void setPSProperty(const OSSymbol *key, OSNumber *n) { properties[key->value] = n->value; }
    void setBatteryInstalled(bool) {} void setExternalConnected(bool v) { flags["ExternalConnected"] = v; }
    void setExternalChargeCapable(bool) {} void setIsCharging(bool v) { flags["IsCharging"] = v; }
    void setCurrentCapacity(unsigned) {} void setMaxCapacity(unsigned) {}
    void setVoltage(unsigned) {} void setAmperage(int) {} void setCycleCount(unsigned) {}
    void updateStatus() {}
};
''' + "\nvoid\n" + function(iokit, "AnnibaleBattery::number")
    code += "\nstatic unsigned\n" + function(iokit, "family_code")
    if "set_u32(" in iokit:
        code += "\nstatic void\n" + function(iokit, "set_u32")
    if "set_data(" in iokit:
        code += "\nstatic void\n" + function(iokit, "set_data")
    if "AnnibaleBattery::dicts(" in iokit:
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::dicts")
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::placeholders")
    code += "\nvoid\n" + function(iokit, "AnnibaleBattery::report")
    code += r'''
static annibale_battery_state published;
static unsigned reports;
static void AnnibaleBatteryReport(const void *p, unsigned size) {
    assert(size == sizeof(published));
    published = *(const annibale_battery_state *)p;
    assert(published.size == size);
    AnnibaleBattery battery; battery.report(&published); reports++;
}
''' + "\n".join(globals_)
    code += "\nint\n" + function(state, "annibale_battery_temperature")
    code += "\nvoid\n" + function(state, "annibale_battery_report")
    code += r'''
#define SDA 0
#define SCL 1
#define OUTPUT (1u << 9)
#define TRACE_REGISTERS 4
''' + "\n".join(defines + mca) + r'''
static uint64_t fake_now = 1;      /* one tick a nanosecond */
static uint64_t mach_absolute_time() { return fake_now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs) { *abs = ns; }
static void lck_mtx_lock(int *) {}
static void lck_mtx_unlock(int *) {}
static int pmic_glink_lock;
static int battery_trace;
static uint32_t trace_refused;
static const uint8_t trace_registers[TRACE_REGISTERS] = {0x0a, 0x14, 0x30, 0x32};
static void battery_trace_sample(const uint16_t *, const uint16_t *, const annibale_battery_state *, bool,
    uint32_t, uint32_t) {}
static uint32_t saved_cfg[2], saved_io[2], input_cfg[2];
static uint32_t dwc3[0x200];
static uintptr_t dwc3_dev = (uintptr_t)dwc3;
static uint16_t readings[8] = {60, 3900, (uint16_t)-200, 2981, 3600, 6000, 6000, 10};
static unsigned completed = 8, reads, restores, charging_calls, word_reads;
static unsigned glitch[8];          /* reads of the gauge's word i that come as 0xffff before its value */
static uint32_t gauge_ffff;
static bool qbg_ok;
static uint16_t qbg_soc = 65, qbg_mv = 4100;
static uint32_t rd(unsigned, unsigned off) { return off == 4 ? 1 : 0; }
static void wr(unsigned, unsigned, uint32_t) { restores++; }
static void line(unsigned, bool) {}
static bool read_word(uint8_t reg, uint16_t *value) {
    const uint8_t expected[] = {0x2c, 0x08, 0x0c, 0x06, 0x10, 0x12, 0x3c, 0x2a};
    unsigned i = reads;
    if (reads > 0 && reg == expected[reads - 1]) {
        i = reads - 1;                  /* the same word again */
    } else {
        assert(reads < 8 && reg == expected[reads]);
        if (reads == completed) return false;
        reads++;
    }
    word_reads++;
    if (glitch[i]) { glitch[i]--; *value = 0xffff; } else { *value = readings[i]; }
    return true;
}
static bool qbg_read_fallback(uint16_t *soc, uint16_t *mv, int16_t *ma) {
    *soc = qbg_soc; *mv = qbg_mv; *ma = -250; return qbg_ok;
}
static charge_limits last_limits;
static bool last_limits_given;
static void stub_poll_and_control(const charge_limits *limits) {
    charging_calls++; last_limits_given = limits != nullptr;
    if (limits) last_limits = *limits;
}
struct sent { uint32_t opcode, property, value; };
static std::vector<sent> sent_log;
static int record_tx(const void *data, uint32_t len) {
    assert(len == sizeof(pmic_mca_request));
    const pmic_mca_request *request = (const pmic_mca_request *)data;
    uint32_t value = 0;
    memcpy(&value, request->data, sizeof(value));
    sent_log.push_back({request->opcode, request->property, value});
    return 0;
}
'''
    code += "\nvoid\n" + function(battery, "annibale_pmic_glink_set_tx")
    code += "\nstatic void\n" + function(battery, "pmic_glink_mca_send_buf")
    code += "\nstatic void\n" + function(battery, "pmic_glink_mca_send")
    code += "\nstatic unsigned\n" + function(battery, "charge_band_for")
    code += "\nstatic void\n" + function(battery, "charge_limits_for")
    code += "\nstatic void\n" + function(battery, "pmic_glink_write_limits")
    code += "\nstatic void\n" + function(battery, "pmic_glink_poll_and_control")
    code += "\nvoid\n" + function(battery, "annibale_pmic_glink_rx")
    code += "\nstatic bool\n" + function(battery, "mca_recent")
    code += "\nstatic int\n" + function(battery, "shown_percent")
    code += "\nstatic bool\n" + function(battery, "usb_host_link")
    code += "\nstatic bool\n" + function(battery, "external_power")
    code += "\nstatic int32_t\n" + function(battery, "charge_status")
    code += "\nstatic bool\n" + function(battery, "gauge_word")
    code += "\nstatic bool\n" + function(battery, "sample").replace("pmic_glink_poll_and_control(",
                                                                    "stub_poll_and_control(")
    torch = (ROOT / "xnu/files/bsd/dev/annibale/annibale_torch.c").read_text()
    code += r'''
#define FLASH_INT_RT_STS 0
#define FLASH_STATUS1 1
static bool lit = true;
static const char *spmi_read16(unsigned, uint8_t *, unsigned) { return nullptr; }
static void say(const char *, ...) {}
static void dark_locked() { lit = false; }
'''
    code += "\nstatic bool\n" + function(torch, "watch_locked")
    code += r'''
static int32_t iokit_temperature() {
    assert(properties.count("Temperature") == 1);
    char xml[100];
    snprintf(xml, sizeof(xml), "<integer size=\"32\">0x%x</integer>", properties["Temperature"]);
    CFStringRef error = nullptr;
    CFTypeRef number = IOCFUnserialize(xml, kCFAllocatorDefault, 0, &error);
    assert(number && !error && CFGetTypeID(number) == CFNumberGetTypeID());
    int result = 0;
    assert(CFNumberGetValue((CFNumberRef)number, kCFNumberIntType, &result));
    CFRelease(number); return result;
}
static void check_sample(int32_t expected, int degrees) {
    reads = restores = 0;
    const unsigned before = reports;
    const unsigned previous_charging_calls = charging_calls;
    assert(sample());
    assert(reports == before + 1 && restores == 8);
    assert(charging_calls == previous_charging_calls + 1);
    assert(published.temperature_hundredths == expected);
    assert(iokit_temperature() == expected);
    assert(annibale_battery_temperature() == degrees);
    lit = true;
    assert(watch_locked() == (degrees <= 45));
    assert(lit == (degrees <= 45));
}
static void check_failure(unsigned expected_charging_calls = 0) {
    reads = restores = 0;
    const unsigned before = reports;
    const unsigned previous_charging_calls = charging_calls;
    const int temperature = annibale_battery_temperature();
    assert(!sample());
    assert(reports == before && restores == 8);
    assert(charging_calls == previous_charging_calls + expected_charging_calls);
    assert(annibale_battery_temperature() == temperature);
}
/* an MCA answer from the DSP: owner, type, opcode, property, result, sequence, value */
static void answer(uint32_t op, uint32_t property, uint32_t result, int32_t value, uint32_t owner = 32778u) {
    uint32_t message[70] = {owner, 1, op, property, result, 7, (uint32_t)value};
    annibale_pmic_glink_rx(message, sizeof(message));
}
static void usb_link(bool up) {     /* RUN_STOP with the link ON, or the link in suspend */
    dwc3[0x704 / 4] = up ? 0x80000000u : 0;
    dwc3[0x70c / 4] = up ? 0 : 3u << 18;
}
static void gauge(uint16_t rsoc, int16_t ma, uint16_t remaining, uint16_t full) {
    readings[0] = rsoc; readings[2] = (uint16_t)ma; readings[4] = remaining; readings[5] = full;
}
static void check_charger(int external, int status, int percent, bool full) {
    readings[3] = 2981; check_sample(2495, 25);
    assert(published.external == external && published.status == status);
    assert(published.percent_hundredths == percent * 100);
    assert(flags["ExternalConnected"] == (external != 0) && flags["AppleRawExternalConnected"] == (external != 0));
    assert(flags["IsCharging"] == (status == 1));
    assert(flags["FullyCharged"] == full);
    assert(properties["AppleRawCurrentCapacity"] == readings[4] && properties["AppleRawMaxCapacity"] == readings[5]);
    assert(last_limits_given && last_limits.enable && last_limits.fv_mv == 4480 && last_limits.ichg_ma == 3000);
}
/* what pmic_glink_poll_and_control() sent: (opcode, property, value) */
static void check_sent(std::vector<sent> expected) {
    assert(sent_log.size() == expected.size());
    for (size_t i = 0; i < expected.size(); i++) {
        assert(sent_log[i].opcode == expected[i].opcode && sent_log[i].property == expected[i].property);
        assert(sent_log[i].value == expected[i].value);
    }
    sent_log.clear();
}
int main(int argc, char **argv) {
    assert(argc == 2);
    const int which = atoi(argv[1]);
    const uint16_t raw[] = {2981, 3081, 3082, 3182, 3187, 2681, 2730, 2331, 3582};
    const int expected[] = {2495, 3495, 3505, 4505, 4555, -505, -15, -4005, 8505};
    const int degrees[] = {25, 35, 35, 45, 46, -5, 0, -40, 85};
    assert(annibale_battery_temperature() == -273 && reports == 0);
    assert(watch_locked());
    {
        AnnibaleBattery boot;
        boot.placeholders();
        assert(dict_properties.count("BatteryData") == 1 && dict_properties["BatteryData"].count() > 0);
        assert(dict_properties.count("ChargerData") == 1 && dict_properties["ChargerData"].count() > 0);
        auto &lt_boot = dict_properties["BatteryData"].children["LifetimeData"];
        assert(lt_boot.count() > 0);
        assert(lt_boot.numbers.count("TimeAtHighSoc") == 0);
        assert(lt_boot.datas.count("TimeAtHighSoc") == 1 && lt_boot.datas["TimeAtHighSoc"].size() >= 4);
        assert(dict_properties["ChargerData"].numbers["VacVoltageLimit"] >= 4335 &&
               dict_properties["ChargerData"].numbers["VacVoltageLimit"] <= 4505);
        dict_properties.clear();
        annibale_battery_state rep = {};
        rep.size = sizeof(rep);
        rep.present = 1;
        rep.percent_hundredths = 8000;
        rep.voltage_uv = 4100000;
        rep.cycles = 15;
        boot.report(&rep);
        assert(dict_properties["BatteryData"].numbers["CycleCount"] == 15);
        auto &lt_rep = dict_properties["BatteryData"].children["LifetimeData"];
        assert(lt_rep.count() > 0 && lt_rep.datas["TimeAtHighSoc"].size() >= 4);
        assert(dict_properties["ChargerData"].numbers["VacVoltageLimit"] >= 4335 &&
               dict_properties["ChargerData"].numbers["VacVoltageLimit"] <= 4505);
        properties.clear();
        dict_properties.clear();
    }
    if (which < 9) {
        readings[3] = raw[which]; check_sample(expected[which], degrees[which]);
    } else if (which < 13) {
        const uint16_t invalid[] = {2330, 3583, 0, UINT16_MAX};
        readings[3] = invalid[which - 9]; check_failure();
        readings[3] = 3187; check_sample(4555, 46);
    } else if (which == 13 || which == 14) {
        completed = which == 13 ? 4 : 6; qbg_ok = true;
        readings[3] = 2681; check_sample(-505, -5);
        assert(published.percent_hundredths == 6800 && published.voltage_uv == 4100000);
    } else if (which == 15) {
        completed = 4; readings[3] = 3187; check_failure();
        assert(properties.count("Temperature") == 0);
    } else if (which == 16 || which == 17) {
        completed = which == 16 ? 0 : 3; qbg_ok = true;
        check_failure(1); assert(properties.count("Temperature") == 0);
        completed = 8; readings[3] = 3187; check_sample(4555, 46);
        completed = 0; check_failure(1); assert(iokit_temperature() == 4555);
        completed = 8; readings[3] = 2981; check_sample(2495, 25);
    } else if (which == 18) {
        completed = 4; check_failure();
        qbg_ok = true; readings[3] = 3583; check_failure();
    } else if (which == 19) {
        readings[0] = 101; check_failure();
        readings[0] = 60; readings[1] = 2499; check_failure();
        readings[1] = 5001; check_failure();
    } else if (which == 20) {
        const int hundredths[] = {-49, -50, -149, -150, 49, 50, 149, 150};
        const int rounded[] = {0, -1, -1, -2, 0, 1, 1, 2};
        for (unsigned i = 0; i < 8; i++) {
            annibale_battery_state b = {}; b.size = sizeof(b);
            b.temperature_hundredths = hundredths[i]; annibale_battery_report(&b);
            assert(annibale_battery_temperature() == rounded[i]);
            assert(iokit_temperature() == hundredths[i]);
        }
    } else if (which == 21) {
        completed = 0; qbg_ok = true; qbg_soc = 101; check_failure();
        qbg_soc = 65; qbg_mv = 5001; check_failure();
        qbg_ok = false; check_failure();
        assert(properties.count("Temperature") == 0);
    } else if (which == 22) {
        completed = 3; check_failure();
        completed = 4; readings[3] = 3583; check_failure();
        assert(properties.count("Temperature") == 0);
        completed = 8; readings[3] = 3187; check_sample(4555, 46);
    } else if (which == 23) {
        assert(shown_percent(6149, 6397, 96) == 99);        /* b5r83: 96.12% raw */
        assert(shown_percent(9699, 10000, 97) == 99 && shown_percent(9700, 10000, 97) == 100);
        assert(shown_percent(6397, 6397, 100) == 100 && shown_percent(7000, 6397, 100) == 100);
        assert(shown_percent(0, 6397, 0) == 0 && shown_percent(1, 10000, 0) == 1);
        assert(shown_percent(3600, 6000, 60) == 62 && shown_percent(50, 0, 55) == 57);
    } else if (which == 24) {
        int32_t v = 0;
        assert(!mca_recent(MCA_VBUS, &v));
        fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        assert(mca_recent(MCA_VBUS, &v) && v == 5144000);
        fake_now += MCA_RECENT_NS; assert(mca_recent(MCA_VBUS, &v));
        fake_now += 1; assert(!mca_recent(MCA_VBUS, &v) && v == 5144000);
        answer(1, 0x20002, 3, 0);                           /* refused: VBUS unknown, not 0 */
        assert(!mca_recent(MCA_VBUS, &v) && v == 5144000);
        answer(1, 0x20002, 0, 120000); assert(mca_recent(MCA_VBUS, &v) && v == 120000);
        answer(2, 0x2008, 0, 0);                            /* a write's answer leaves reads alone */
        assert(pmic_glink_state.mca[MCA_INPUT_CURR].written_at == fake_now && pmic_glink_state.mca[MCA_INPUT_CURR].at == 0);
        answer(1, 0x2001, 0, 5); assert(mca_recent(MCA_CHG_STATUS, &v) && v == 5);
        answer(1, 0x20002, 0, 4500000, 32777u);             /* another owner's */
        uint32_t short_message[6] = {32778u, 1, 1, 0x20002, 0, 9};
        annibale_pmic_glink_rx(short_message, sizeof(short_message));
        answer(1, 0x9999, 0, 1);
        assert(mca_recent(MCA_VBUS, &v) && v == 120000);
    } else if (which == 25) {
        assert(external_power(true, 5144000, -139000, false));      /* a supply weaker than the phone */
        assert(!external_power(true, 0, -400000, true));            /* VBUS decides over the link */
        assert(!external_power(true, 120000, -30000, false));
        assert(external_power(true, 0, 80000, false));              /* charge flows in */
        assert(external_power(false, 0, -300000, true) && !external_power(false, 0, -300000, false));
        assert(external_power(false, 0, 60000, false) && !external_power(false, 0, 49000, false));
        /* without the charger's state the current decides */
        assert(charge_status(false, -1, 200000, 100) == 2 && charge_status(true, -1, 200000, 95) == 1);
        assert(charge_status(true, -1, -139000, 99) == 3 && charge_status(true, -1, -5000, 100) == 4);
        assert(charge_status(true, -1, 49000, 100) == 4 && charge_status(true, -1, 50000, 100) == 1);
        assert(charge_status(true, 8, 200000, 95) == 1 && charge_status(true, 8, 0, 95) == 3);   /* not a state */
        /* with it the charger decides: trickle to taper charge, the rest does not */
        for (int32_t state = 1; state <= 4; state++) {
            assert(charge_status(true, state, -719000, 96) == 1 && charge_status(true, state, 0, 100) == 1);
        }
        const int32_t stopped[] = {0, 5, 6, 7};
        for (int32_t state : stopped) {
            assert(charge_status(true, state, 200000, 99) == 3 && charge_status(true, state, 0, 100) == 4);
            assert(charge_status(false, state, 0, 100) == 2);
        }
        assert(usb_host_link(0x80000000u, 0) && usb_host_link(0x80000004u, 4));
        assert(!usb_host_link(0, 0) && !usb_host_link(0x80000000u, 3u << 18) && !usb_host_link(0x80000000u, 4u << 18));
    } else if (which == 26) {
        /* on the computer's port, the cable pulled, plugged in again: VBUS answers each time */
        usb_link(true); fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        gauge(96, -139, 6149, 6397); check_charger(1, 3, 99, false);
        assert(dict_properties["AdapterDetails"].numbers["Family"] == 0xe0004000);
        fake_now += 5 * NSEC_PER_SEC; usb_link(false); answer(1, 0x20002, 0, 300000);
        gauge(96, -400, 6140, 6397); check_charger(0, 2, 99, false);
        assert(dict_properties["AdapterDetails"].numbers["Family"] == 0);
        fake_now += 5 * NSEC_PER_SEC; usb_link(true); answer(1, 0x20002, 0, 5100000);
        gauge(96, 200, 6150, 6397); check_charger(1, 1, 99, false);
    } else if (which == 27) {
        /* the DSP goes quiet with the cable: its last VBUS counts for MCA_RECENT_NS, then nothing does */
        usb_link(true); fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        gauge(96, -139, 6149, 6397); check_charger(1, 3, 99, false);
        usb_link(false); gauge(96, -400, 6140, 6397);
        fake_now += MCA_RECENT_NS; check_charger(1, 3, 99, false);
        fake_now += 1; check_charger(0, 2, 99, false);
    } else if (which == 28) {
        /* no DSP: charge flowing in, then a host's link, then neither */
        usb_link(false); gauge(95, 76, 6080, 6397); check_charger(1, 1, 98, false);
        assert(dict_properties["AdapterDetails"].numbers["Family"] == 0xe0004004);
        gauge(95, -50, 6080, 6397); usb_link(true); check_charger(1, 3, 98, false);
        usb_link(false); check_charger(0, 2, 98, false);
    } else if (which == 30) {
        charge_limits l = {};
        const unsigned bands[] = {7, 6, 9, 10, 3, 0, 1};
        const int32_t at[] = {3645, 2500, 4900, 5600, 1000, -1000, 0};
        const uint32_t fv[] = {4470, 4480, 4070, 4070, 4500, 4500, 4500}, ma[] = {3000, 3000, 3000, 0, 1376, 0, 535};
        for (unsigned i = 0; i < 7; i++) {
            assert(charge_band_for(at[i], -1) == bands[i]);
            charge_limits_for(bands[i], 4390, &l);
            assert(l.fv_mv == fv[i] && l.iterm_ma == 344 && l.enable == (ma[i] != 0));
            assert(!l.enable || l.ichg_ma == ma[i]);
        }
        /* hysteresis only on the way back to 23..35 C */
        assert(charge_band_for(4700, 9) == 9 && charge_band_for(4599, 9) == 8);
        assert(charge_band_for(5400, 10) == 10 && charge_band_for(5299, 10) == 9);
        assert(charge_band_for(5500, 9) == 10 && charge_band_for(3500, 6) == 7);
        assert(charge_band_for(3400, 7) == 7 && charge_band_for(3299, 7) == 6);
        assert(charge_band_for(350, 1) == 1 && charge_band_for(500, 1) == 2 && charge_band_for(-50, 2) == 1);
        charge_limits_for(6, 4529, &l); assert(l.enable);
        charge_limits_for(6, 4530, &l); assert(!l.enable);
    } else if (which == 31) {
        const charge_limits cool = {true, 3000, 4480, 344}, warm = {true, 3000, 4470, 344}, hot = {false, 0, 4070, 344};
        const sent chgr = {1, 0x2001, 0}, vbus = {1, 0x20002, 0};
        pmic_glink_poll_and_control(&cool); assert(sent_log.empty());      /* no DSP yet */
        annibale_pmic_glink_set_tx(record_tx);
        pmic_glink_poll_and_control(&cool);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4480}, {2, 0x2006, 344}, {2, 0x2019, 0},
                    {2, 0x2008, 2500}, {2, 0x2005, 3000}, {2, 0x2003, 1}, chgr, vbus});
        pmic_glink_poll_and_control(&cool); check_sent({chgr, vbus});
        pmic_glink_poll_and_control(&cool); check_sent({chgr, vbus});
        pmic_glink_poll_and_control(&cool);                                 /* every third sample, no pause */
        check_sent({{2, 0x2007, 4480}, {2, 0x2006, 344}, {2, 0x2019, 0}, {2, 0x2008, 2500}, {2, 0x2005, 3000},
                    {2, 0x2003, 1}, chgr, vbus});
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 344}, {2, 0x2019, 0}, {2, 0x2008, 2500},
                    {2, 0x2005, 3000}, {2, 0x2003, 1}, chgr, vbus});
        pmic_glink_poll_and_control(nullptr); check_sent({chgr, vbus});      /* no temperature */
        pmic_glink_poll_and_control(&hot);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4070}, {2, 0x2006, 344}, {2, 0x2019, 0}, {2, 0x2008, 2500},
                    {2, 0x2003, 0}, chgr, vbus});
        battery_trace = 1; pmic_glink_poll_and_control(&hot);
        assert(sent_log.size() == MCA_KEPT && sent_log.back().property == 0x20002);
        for (const sent &request : sent_log) assert(request.opcode == 1);   /* reads only, 0x2015 among them */
        sent_log.clear(); battery_trace = 0;
        annibale_pmic_glink_set_tx(record_tx);                              /* the DSP's channel again */
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 344}, {2, 0x2019, 0},
                    {2, 0x2008, 2500}, {2, 0x2005, 3000}, {2, 0x2003, 1}, chgr, vbus});
    } else if (which == 29) {
        /* full as the phone shows it: 98.48% raw on a charger, the DSP not answering for the charger */
        fake_now = 1000; answer(1, 0x20002, 0, 5050000);
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        gauge(98, 60, 6300, 6397); check_charger(1, 1, 100, false);
        answer(1, 0x20002, 0, 0); gauge(98, -300, 6300, 6397); check_charger(0, 2, 100, false);
    } else if (which == 32) {
        /* the charger's state from the DSP, as s1e answered it on a computer's port */
        usb_link(true); fake_now = 1000;
        answer(1, 0x20002, 0, 5119000); answer(1, 0x2001, 0, 3);
        gauge(96, -719, 6114, 6397); check_charger(1, 1, 99, false);       /* fast charge, weaker than the draw */
        answer(1, 0x2001, 0, 4); gauge(96, 204, 6114, 6397); check_charger(1, 1, 99, false);    /* taper */
        answer(1, 0x2001, 0, 5); gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);      /* terminated */
        gauge(96, 30, 6206, 6397); check_charger(1, 4, 100, true);          /* 97.01% raw: full */
        answer(1, 0x2001, 0, 4); check_charger(1, 1, 100, false);           /* recharging at 100% */
        answer(1, 0x2001, 0, 6); gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);      /* paused */
        answer(1, 0x2001, 0, 5);
        fake_now += 5 * NSEC_PER_SEC; usb_link(false); answer(1, 0x20002, 0, 300000);
        gauge(96, -400, 6090, 6397); check_charger(0, 2, 99, false);        /* the cable pulled */
        fake_now += 5 * NSEC_PER_SEC; usb_link(true); answer(1, 0x20002, 0, 5100000);
        gauge(96, 150, 6090, 6397); check_charger(1, 3, 99, false);         /* the charger's state still decides */
        fake_now += MCA_RECENT_NS; answer(1, 0x20002, 0, 5100000);
        check_charger(1, 1, 99, false);                                      /* its state too old: the current */
    } else if (which == 33) {
        /* words of all ones: read again, and a sample the gauge cannot give is not published */
        fake_now = 1000; answer(1, 0x20002, 0, 5070000);
        glitch[4] = 1; word_reads = 0; gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);
        assert(word_reads == 9 && gauge_ffff == 1 && properties["AppleRawCurrentCapacity"] == 6092);
        glitch[5] = 1; check_charger(1, 3, 99, false);
        assert(gauge_ffff == 2 && properties["AppleRawMaxCapacity"] == 6397);
        glitch[2] = 1; gauge(96, 150, 6092, 6397); check_charger(1, 1, 99, false);
        assert(published.current_ua == 150000 && gauge_ffff == 3);
        const unsigned capacity[] = {4, 5, 6};
        for (unsigned word : capacity) {
            glitch[word] = 2; check_failure();
            assert(properties["AppleRawCurrentCapacity"] == 6092 && properties["AppleRawMaxCapacity"] == 6397);
        }
        readings[4] = 32768; check_failure(); readings[4] = 6092;
        glitch[7] = 2; readings[3] = 2981; check_sample(2495, 25);           /* CycleCount() can be 0xffff */
        assert(published.cycles == 0xffff);
        glitch[2] = 2; check_sample(2495, 25); assert(published.current_ua == -1000);   /* and Current() */
    } else {
        /* the raw charge at the edges of the shown 99% and 100%, and what is published with it */
        assert(shown_percent(6092, 6397, 96) == 99 && shown_percent(6205, 6397, 97) == 99);
        assert(shown_percent(6206, 6397, 97) == 100 && shown_percent(6397, 6397, 100) == 100);
        assert(shown_percent(9216, 10000, 92) == 96 && shown_percent(9215, 10000, 92) == 95);
        fake_now = 1000; answer(1, 0x20002, 0, 5070000); answer(1, 0x2001, 0, 5);
        gauge(96, 0, 6205, 6397); check_charger(1, 3, 99, false);
        gauge(97, 0, 6206, 6397); check_charger(1, 4, 100, true);
        assert(properties["NominalChargeCapacity"] == 6397 && properties["DesignCapacity"] == 6000);
    }
}
'''
    return code


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--revision", help="compile sampling and publication from this Git revision")
    args = parser.parse_args()
    failures = []
    with tempfile.TemporaryDirectory(prefix="battery-temperature-") as directory:
        path = Path(directory)
        cpp, exe = path / "check.cpp", path / "check"
        cpp.write_text(build(args.revision))
        subprocess.run(["c++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers", str(cpp),
                        "-framework", "CoreFoundation", "-framework", "IOKit", "-o", str(exe)], check=True)
        for case in range(CASES):
            result = subprocess.run([str(exe), str(case)], capture_output=True, text=True)
            if result.returncode:
                failures.append(case)
                print(f"case {case}: FAIL: {result.stderr.strip()}")
            elif case == 6 and "T=-0.15 C" not in result.stdout:
                failures.append(case)
                print("case 6: FAIL: negative sub-degree temperature missing from log")
    print(f"battery temperature and charger: {CASES - len(failures)}/{CASES} cases passed; failed={failures}")
    raise SystemExit(bool(failures))


if __name__ == "__main__":
    main()
