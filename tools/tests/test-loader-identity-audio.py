#!/usr/bin/env python3
"""The iPhone's acoustic id in the loader's device tree (/product/audio/acoustic-id).

1. mkidentity.py --audio on a synthetic device tree: the header gains PREFIXidentity_audio with
   acoustic-id alone, byte for byte as the tree has it; without --audio nothing changes; a tree
   without /product/audio, or with an acoustic-id that is not four bytes, stops the script.
2. The committed identity_v57.h carries acoustic-id 8023 (the AID8023 tunings of iOS 26 for
   iPhone18,3). When the firmware's tree is on this machine (out/ipsw/v57/26/DeviceTree.v57ap.bin)
   the header is made again from it with the documented flags and must come out identical.
3. The production /product block of xnuloader/loader_05_layout_run_kernel.inc, compiled with the
   production device-tree writer and identity table: for v57 /product has an audio node holding
   name and acoustic-id only and the log says "product/audio: acoustic-id 8023", for d22 no audio
   node and no such line; haptics stays where it was.
Usage: python3 tools/tests/test-loader-identity-audio.py"""
import importlib.util
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER = ROOT / "xnuloader"
spec = importlib.util.spec_from_file_location("mkidentity", LOADER / "mkidentity.py")
mk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mk)
fails = []


def ck(cond, name):
    if not cond:
        fails.append(name)


def node(props, children=()):
    """A flattened Apple device tree node, the layout mkidentity.parse reads."""
    out = struct.pack("<II", len(props), len(children))
    for name, value in props:
        out += name.encode().ljust(32, b"\0") + struct.pack("<I", len(value)) + value + b"\0" * (-len(value) % 4)
    return out + b"".join(children)


def tree(audio):
    product_children = [node([("name", b"haptics\0"), ("closed-loop", b"\1\0\0\0")]),
                        node([("name", b"camera\0"), ("flash", b"\1\0\0\0")])]
    if audio is not None:
        product_children.append(node([("name", b"audio\0"), ("AAPL,phandle", b"\x72\1\0\0")] + audio))
    product = node([("name", b"product\0"), ("product-name", b"Test\0")], product_children)
    buttons = node([("name", b"buttons\0"), ("home-button-type", b"\2\0\0\0")])
    return node([("name", b"device-tree\0"), ("model", b"iPhone99,9\0")], [product, buttons])


def mkidentity(directory, blob, *flags):
    path = Path(directory) / "dt.bin"
    path.write_bytes(blob)
    return subprocess.run([sys.executable, str(LOADER / "mkidentity.py"), "--prefix", "t_", *flags, str(path)],
                          capture_output=True, text=True)


def table(header, label):
    """The properties and data bytes of one emitted table, or None."""
    m = re.search(r"static const struct identity_prop %s\[\] = \{\n(.*?)\};\nstatic const unsigned char "
                  r"%s_data\[\] = \{\n(.*?)\};" % (label, label), header, re.S)
    if not m:
        return None
    props = re.findall(r'\{ "([^"]+)", (\d+), (\d+) \}', m.group(1))
    data = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-f]{2})", m.group(2)))
    return [(n, data[int(o):int(o) + int(l)]) for n, o, l in props]


def check_mkidentity(directory):
    audio = [("acoustic-id", struct.pack("<I", 8023)), ("supports-audio-mix", b"\1\0\0\0"),
             ("mic-trim-gains-0", b"syscfg/MiGH\0")]
    r = mkidentity(directory, tree(audio), "--buttons", "--audio")
    ck(r.returncode == 0, "mkidentity_audio_runs\n" + r.stderr)
    ck(table(r.stdout, "t_identity_audio") == [("acoustic-id", b"\x57\x1f\0\0")], "mkidentity_audio_only_acoustic_id")
    ck(table(r.stdout, "t_identity_haptics") == [("closed-loop", b"\1\0\0\0")], "mkidentity_haptics_unchanged")
    plain = mkidentity(directory, tree(audio), "--buttons")
    ck(plain.returncode == 0 and "identity_audio" not in plain.stdout, "mkidentity_no_audio_without_flag")
    ck(r.stdout.startswith(plain.stdout), "mkidentity_audio_appends_only")
    for tag, bad in (("missing", None), ("short", [("acoustic-id", b"\x57\x1f")])):
        r = mkidentity(directory, tree(bad), "--audio")
        ck(r.returncode != 0 and "acoustic-id" in r.stderr and "identity_audio" not in r.stdout,
           "mkidentity_rejects_" + tag)


def check_header():
    header = (LOADER / "identity_v57.h").read_text()
    ck(table(header, "v57_identity_audio") == [("acoustic-id", struct.pack("<I", 8023))], "v57_header_acoustic_id_8023")
    ck(table(LOADER.joinpath("identity.h").read_text(), "identity_audio") is None, "d22_header_has_no_audio")
    firmware = ROOT / "out/ipsw/v57/26/DeviceTree.v57ap.bin"
    if firmware.is_file():
        r = subprocess.run([sys.executable, str(LOADER / "mkidentity.py"), "--prefix", "v57_", "--buttons", "--audio",
                            str(firmware)], capture_output=True, text=True)
        ck(r.returncode == 0 and r.stdout == header, "v57_header_regenerates_from_firmware")
        print("identity_v57.h made again from the firmware's device tree: " + ("same" if r.stdout == header else "DIFFERENT"))
    else:
        print("no out/ipsw/v57/26/DeviceTree.v57ap.bin here: the regeneration check is left out")


def function(text, name):
    start = text.index("\n" + name + "(")
    start = text.rfind("\nstatic ", 0, start) + 1
    return text[start:text.index("\n}\n", start) + 3]


def check_device_tree(directory):
    base = (LOADER / "loader_01_base_log_dt.inc").read_text()
    layout = (LOADER / "loader_05_layout_run_kernel.inc").read_text()
    a = layout.index("\t/* the product: screen class")
    b = layout.index("\t/* MobileGestalt reads the home-button type")
    identity = base[base.index("struct identity_table {"):base.index("static void\ndt_identity(")]
    source = ("#include <stdint.h>\n#include <stdio.h>\n#include <string.h>\n"
              "static char said[64];\n"
              "static void print(const char *f, const char *name, uint64_t v) { snprintf(said, sizeof(said), f, name, (unsigned)v); }\n"
              + base[base.index("struct dt_writer {"):base.index("};", base.index("struct dt_writer {")) + 3]
              + "\n" + "".join(function(base, n) for n in ("str_len", "str_eq", "dt_prop", "dt_prop_str", "dt_prop_u32"))
              + (LOADER / "identity.h").read_text() + (LOADER / "identity_v57.h").read_text()
              + "static int gamut_p3;\nstatic int front_cam_rotation_isp = 0;\n" + identity
              + "".join(function(base, n) for n in ("dt_identity", "dt_identity_one", "dt_begin", "dt_end"))
              + "static uint8_t buf[1 << 16];\n"
              "int main(int argc, char **argv)\n{\n"
              "\tconst struct identity *id = &identities[argv[1][0] - '0'];\n"
              "\tint torch_requested = 1, camera_requested = 0;\n"
              "\tstruct dt_writer w = { buf, buf, { 0 }, 0 };\n"
              "\tdt_begin(&w, \"device-tree\");\n" + layout[a:b] + "\tdt_end(&w);\n"
              "\tfwrite(buf, 1, (size_t)(w.cur - buf), stdout);\n\tfputs(said, stderr);\n\t(void)argc;\n\treturn 0;\n}\n")
    c, binary = Path(directory) / "dt.c", Path(directory) / "dt"
    c.write_text(source)
    r = subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        str(c), "-o", str(binary)], capture_output=True, text=True)
    if r.returncode != 0:
        fails.append("dt_compile\n" + r.stderr)
        return
    for index, name in enumerate(("d22", "v57")):
        run = subprocess.run([str(binary), str(index)], capture_output=True, check=True)
        blob = run.stdout
        ck(run.stderr == (b"product/audio: acoustic-id 8023\n" if name == "v57" else b""), name + "_dt_log_line")
        root, end = mk.parse(blob)
        ck(end == len(blob), name + "_dt_consumed_whole")
        product = {mk.name_of(c): c for c in root[1]}.get("product")
        children = {mk.name_of(c): c for c in product[1]} if product else {}
        ck("haptics" in children and "camera" in children, name + "_dt_haptics_camera_kept")
        if name == "v57":
            props = children.get("audio", ([], []))[0]
            ck(props == [("name", b"audio\0"), ("acoustic-id", struct.pack("<I", 8023))], "v57_dt_audio_acoustic_id")
        else:
            ck("audio" not in children, "d22_dt_no_audio")


def main():
    with tempfile.TemporaryDirectory(prefix="loader-identity-audio-") as directory:
        check_mkidentity(directory)
        check_header()
        check_device_tree(directory)
    if fails:
        print("\n".join("FAIL " + f for f in fails))
        sys.exit(1)
    print("identity audio: mkidentity, header and device tree checks passed")


if __name__ == "__main__":
    main()
