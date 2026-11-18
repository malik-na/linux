#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check which device trees let the M5 hotspot fan assistance set fans.

drivers/gpu/drm/asahi/g17/fans.c reads the SMC hwmon node: the TCMb hotspot as
the SoC die zone's only key, and settable fans a policy may set
(apple,fan-manual-control), with every fan the kernel fan request would write
(each fan naming a mode key) among them. asahi_fans_hotspot_described() decides
whether the governor runs for it at all (some available node, with available
parents, describes it); asahi_fans_request_described() lets a request through
only when the node of the provider it writes to describes it.

This compiles those functions unchanged against libfdt, with a recording stand-in
for macsmc_hwmon_fans_request(), and runs them on synthetic trees and on the
T6050 board trees, including the J716c with the complete #2208 description. For
each provider node it reports whether the request went through and the fans the
request would write (mode, target, minimum and maximum keys named), and checks
that an accepted request writes a non-empty set of fans that all have
apple,fan-manual-control. --mutation drops one condition, which a synthetic
case or a board tree must catch.
"""

import argparse
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
FIRST = "static bool asahi_fan_settable(const struct device_node *fan)"
LAST = "int asahi_fans_request_described(struct device *dev, unsigned int permille,"

# Board trees: the exact fans the request may write there, or None when the tree
# does not select the assistance.
BOARDS = {
    # The SoC die zone is deleted for temperature discovery: no hotspot zone.
    "t6050-j714s": None,
    # The SMC drives the fans: no apple,fan-manual-control.
    "t6050-j716s": None,
    "t6050-j775d": None,
}
J716C_FANS = ["fan-F0Ac", "fan-F1Ac"]

# The J716c's SMC hwmon description in #2208 (its include and its node), appended
# to a tree that does not carry it yet.
J716C_2208 = """
#include "hwmon-fan-dual.dtsi"
&smc_hwmon {
	status = "okay";
	fan-F0Ac { apple,fan-mode = "F0md"; apple,fan-manual-control; };
	fan-F1Ac { apple,fan-mode = "F1md"; apple,fan-manual-control; };
};
"""

KEYS = ('apple,key-id = "F{n}Ac"; apple,fan-minimum = "F{n}Mn"; apple,fan-maximum = "F{n}Mx"; '
        'apple,fan-target = "F{n}Tg"; ')
MODE = KEYS + 'apple,fan-mode = "F{n}md"; '
MANUAL = "apple,fan-manual-control;"
TCMB = 'apple,soc-die-keys = "TCMb";'

# name: (hwmon properties, [per-fan properties], fans written or None)
SYNTHETIC = {
    "both": (TCMB, [MODE + MANUAL, MODE + MANUAL], ["fan-F0Ac", "fan-F1Ac"]),
    "one-fan": (TCMB, [MODE + MANUAL], ["fan-F0Ac"]),
    # The second fan names no mode key, so the request never writes it.
    "manual-and-monitor-only": (TCMB, [MODE + MANUAL, KEYS], ["fan-F0Ac"]),
    # The request would write the first fan too: one opened fan does not open its sibling.
    "second-fan-only": (TCMB, [MODE, MODE + MANUAL], None),
    "first-fan-only": (TCMB, [MODE + MANUAL, MODE], None),
    # Opened, but without the keys to set it: nothing the request could write.
    "manual-without-keys": (TCMB, ['apple,fan-mode = "F{n}md"; ' + MANUAL], None),
    "manual-without-mode": (TCMB, [KEYS + MANUAL], None),
    "no-manual-fan": (TCMB, [MODE], None),
    "no-fans": (TCMB, [], None),
    "no-die-zone": ("", [MODE + MANUAL], None),
    "other-die-key": ('apple,soc-die-keys = "Tg0D";', [MODE + MANUAL], None),
    "die-zone-of-several": ('apple,soc-die-keys = "TCMb", "Tg0D";', [MODE + MANUAL], None),
    "temperature-node-only": ('temperature-TCMb { apple,key-id = "TCMb"; };',
                              [MODE + MANUAL], None),
}

HARNESS = r"""
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"

static const void *blob;
struct device_node { int offset; };
struct device { struct device_node *of_node; };

static void free_node(struct device_node **node) { free(*node); }
#define __free(kind) __attribute__((cleanup(free_node)))

static struct device_node *node_at(int offset)
{
	struct device_node *node = malloc(sizeof(*node));
	if (!node)
		abort();
	node->offset = offset;
	return node;
}

static struct device_node *of_node_get(struct device_node *np)
{
	return np ? node_at(np->offset) : NULL;
}

static void of_node_put(struct device_node *np)
{
	free(np);
}

static struct device_node *of_get_parent(const struct device_node *np)
{
	int offset = fdt_parent_offset(blob, np->offset);

	return offset < 0 ? NULL : node_at(offset);
}

static struct device_node *of_get_next_child_with_prefix(const struct device_node *parent,
		struct device_node *prev, const char *prefix)
{
	int offset = prev ? fdt_next_subnode(blob, prev->offset)
			  : fdt_first_subnode(blob, parent->offset);
	free(prev);
	for (; offset >= 0; offset = fdt_next_subnode(blob, offset))
		if (!strncmp(fdt_get_name(blob, offset, NULL), prefix, strlen(prefix)))
			return node_at(offset);
	return NULL;
}

#define for_each_child_of_node_with_prefix(parent, child, prefix)	\
	for (struct device_node *child __free(device_node) =		\
	     of_get_next_child_with_prefix(parent, NULL, prefix);	\
	     child != NULL;						\
	     child = of_get_next_child_with_prefix(parent, child, prefix))

static struct device_node *of_find_compatible_node(struct device_node *from, const char *type,
						   const char *compatible)
{
	int offset = fdt_node_offset_by_compatible(blob, from ? from->offset : -1, compatible);

	(void)type;
	free(from);
	return offset < 0 ? NULL : node_at(offset);
}

#define for_each_compatible_node(dn, type, compatible)			\
	for (dn = of_find_compatible_node(NULL, type, compatible); dn;	\
	     dn = of_find_compatible_node(dn, type, compatible))

static bool of_device_is_available(const struct device_node *np)
{
	const char *status = fdt_getprop(blob, np->offset, "status", NULL);

	return !status || !strcmp(status, "okay") || !strcmp(status, "ok");
}

static bool of_property_read_bool(const struct device_node *np, const char *name)
{
	return fdt_getprop(blob, np->offset, name, NULL) != NULL;
}

static bool of_property_present(const struct device_node *np, const char *name)
{
	return of_property_read_bool(np, name);
}

static int of_property_count_strings(const struct device_node *np, const char *name)
{
	return fdt_stringlist_count(blob, np->offset, name);
}

static int of_property_match_string(const struct device_node *np, const char *name,
				    const char *string)
{
	return fdt_stringlist_search(blob, np->offset, name, string);
}

/*
 * The writer: macsmc_hwmon_fans_request() sets each fan whose node names its
 * mode, target, minimum and maximum keys. Prints those fans.
 */
static int requests;
static int macsmc_hwmon_fans_request(struct device *dev, unsigned int permille,
				     unsigned int min_step_rpm)
{
	int fan;

	(void)permille;
	(void)min_step_rpm;
	requests++;
	fdt_for_each_subnode(fan, blob, dev->of_node->offset) {
		const char *name = fdt_get_name(blob, fan, NULL);

		if (strncmp(name, "fan-", 4) ||
		    !fdt_getprop(blob, fan, "apple,fan-mode", NULL) ||
		    !fdt_getprop(blob, fan, "apple,fan-target", NULL) ||
		    !fdt_getprop(blob, fan, "apple,fan-minimum", NULL) ||
		    !fdt_getprop(blob, fan, "apple,fan-maximum", NULL))
			continue;
		printf(" %s=%s", name, fdt_getprop(blob, fan, "apple,fan-manual-control", NULL)
					? "manual" : "closed");
	}
	return 5000;
}

FUNCTION_BODY

/*
 * Prints whether the governor runs for the assistance, then for every hwmon
 * node as the provider: its path, whether a request on it went through, and
 * the fans it wrote.
 */
int main(int argc, char **argv)
{
	static char buffer[1 << 22];
	FILE *file = fopen(argv[1], "rb");
	int hwmon;

	if (argc != 2 || !file || fread(buffer, 1, sizeof(buffer), file) == 0)
		return 2;
	blob = buffer;
	printf("%s\n", asahi_fans_hotspot_described() ? "governs" : "idle");
	for (hwmon = fdt_node_offset_by_compatible(blob, -1, "apple,smc-hwmon"); hwmon >= 0;
	     hwmon = fdt_node_offset_by_compatible(blob, hwmon, "apple,smc-hwmon")) {
		char path[256];
		struct device_node node = { .offset = hwmon };
		struct device dev = { .of_node = &node };
		int ret;

		fdt_get_path(blob, hwmon, path, sizeof(path));
		printf("%s", path);
		requests = 0;
		ret = asahi_fans_request_described(&dev, 1000, 0);
		printf(" %s\n", ret == -EPERM && !requests ? "refused" : "accepted");
	}
	return 0;
}
"""


def extract(tree, mutation):
    source = (tree / "drivers/gpu/drm/asahi/g17/fans.c").read_text()
    start = source.index(FIRST)
    end = source.index("\n}\n", source.index(LAST)) + 3
    body = source[start:end]
    patterns = {
        "drop-fans": (r'of_property_read_bool\(child, "apple,fan-manual-control"\)', "true"),
        "drop-siblings": (r'if \(!manual && of_property_present\(child, "apple,fan-mode"\)\)\n'
                          r'\s*return false;\n', ""),
        "drop-hotspot": (r'of_property_count_strings\(np, "apple,soc-die-keys"\) != 1 \|\|\s*'
                         r'of_property_match_string\(np, "apple,soc-die-keys", "TCMb"\) != 0',
                         "false"),
        "drop-settable": (r'manual && asahi_fan_settable\(child\)', "manual"),
        "drop-provider-check": (r'if \(permille && !asahi_hotspot_node_described\(dev->of_node\)\)'
                                r'\n\s*return -EPERM;\n', ""),
    }
    if mutation:
        pattern, replacement = patterns[mutation]
        body, n = re.subn(pattern, replacement, body)
        if n != 1:
            raise SystemExit(f"mutation {mutation} did not apply")
    return body


def build(tree, output, mutation):
    libfdt = tree / "scripts/dtc/libfdt"
    harness = output / "harness.c"
    harness.write_text(HARNESS.replace("FUNCTION_BODY", extract(tree, mutation)))
    binary = output / "harness"
    sources = [libfdt / f for f in ("fdt.c", "fdt_ro.c", "fdt_strerror.c")]
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
                    "-I", str(libfdt), "-o", str(binary), str(harness)] + [str(s) for s in sources],
                   check=True)
    return binary


def run(binary, dtb):
    """Returns (governs, {provider path: written fans or None when refused})."""
    lines = subprocess.check_output([str(binary), str(dtb)], text=True).splitlines()
    providers = {}
    for line in lines[1:]:
        path, *rest = line.split()
        verdict = rest[-1]
        providers[path] = rest[:-1] if verdict == "accepted" else None
    return lines[0] == "governs", providers


def dtc_compile(dtc, source, dtb):
    subprocess.run([dtc, "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb)], input=source, check=True)


def compile_board(tree, output, dtc, board, extra=""):
    apple = tree / "arch/arm64/boot/dts/apple"
    source = (apple / f"{board}.dts").read_text() + extra
    command = ["cpp", "-nostdinc", "-undef", "-D__DTS__",
               "-I", str(tree / "scripts/dtc/include-prefixes"), "-I", str(apple),
               "-x", "assembler-with-cpp", "-"]
    dtb = output / f"{board}{'-2208' if extra else ''}.dtb"
    dtc_compile(dtc, subprocess.check_output(command, input=source.encode(), cwd=apple), dtb)
    return dtb


def hwmon_node(name, zone, fans, status=""):
    nodes = "".join(f"\t\tfan-F{n}Ac {{ {props.format(n=n)} }};\n" for n, props in enumerate(fans))
    return (f"\t{name} {{ {status} hwmon {{ compatible = \"apple,smc-hwmon\";\n"
            f"\t\t{zone}\n{nodes}\t}}; }};\n")


def compile_synthetic(output, dtc, name, nodes):
    dtb = output / f"synthetic-{name}.dtb"
    dtc_compile(dtc, ("/dts-v1/;\n/ {\n" + nodes + "};\n").encode(), dtb)
    return dtb


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--dtc", required=True, help="this kernel's built scripts/dtc/dtc")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mutation", choices=("drop-fans", "drop-siblings", "drop-hotspot",
                                               "drop-settable", "drop-provider-check"))
    args = parser.parse_args()
    tree = args.tree.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    binary = build(tree, args.output, args.mutation)
    failures = 0

    def check(label, dtb, want, governs=None):
        """want: {provider path suffix: exact fans written, or None when refused}."""
        nonlocal failures
        got_governs, providers = run(binary, dtb)
        if governs is None:
            governs = any(fans for fans in want.values())
        problems = []
        if got_governs != governs:
            problems.append(f"governs {got_governs}, expected {governs}")
        for suffix in want:
            if not any(path.endswith(suffix) for path in providers):
                problems.append(f"no provider ending in {suffix} was reported")
        for path, written in providers.items():
            expected = next((fans for suffix, fans in want.items() if path.endswith(suffix)), None)
            names = None if written is None else [w.split("=")[0] for w in written]
            if written is not None and (not written or any(w.endswith("=closed") for w in written)):
                problems.append(f"{path} accepted and writes {written or 'no fan'}")
            if names != expected:
                problems.append(f"{path} writes {names}, expected {expected}")
        if problems:
            failures += 1
            print(f"FAIL line {sys._getframe(1).f_lineno}: {label}: {'; '.join(problems)}")
        else:
            print(f"ok {label}: {'governs' if got_governs else 'idle'} {providers}")

    for name, (zone, fans, written) in SYNTHETIC.items():
        check(f"synthetic {name}",
              compile_synthetic(args.output, args.dtc, name, hwmon_node("smc", zone, fans)),
              {"/smc/hwmon": written})
    # A disabled SMC whose hwmon child is opted in, before a live SMC whose fans are not: the
    # governor stays idle, and the live provider's request is refused.
    check("synthetic opted-in-under-disabled-parent",
          compile_synthetic(args.output, args.dtc, "disabled-parent",
                            hwmon_node("smc0", TCMB, [MODE + MANUAL], 'status = "disabled";')
                            + hwmon_node("smc1", TCMB, [MODE])),
          {"/smc0/hwmon": ["fan-F0Ac"], "/smc1/hwmon": None}, governs=False)
    check("synthetic disabled-hwmon-node",
          compile_synthetic(args.output, args.dtc, "disabled-node",
                            hwmon_node("smc", TCMB + ' status = "disabled";', [MODE + MANUAL])),
          {"/hwmon": ["fan-F0Ac"]}, governs=False)
    for board, written in BOARDS.items():
        check(board, compile_board(tree, args.output, args.dtc, board), {"/hwmon": written})
    # The J716c as the tree has it (with #2208 its hwmon node is enabled and describes both),
    # and with #2208's description added where it is not there yet.
    dtb = compile_board(tree, args.output, args.dtc, "t6050-j716c")
    has_2208 = "hwmon-fan-dual.dtsi" in (tree / "arch/arm64/boot/dts/apple/t6050-j716c.dts").read_text()
    check(f"t6050-j716c ({'with' if has_2208 else 'without'} #2208)", dtb,
          {"/hwmon": J716C_FANS if has_2208 else None})
    if not has_2208:
        check("t6050-j716c with #2208 added",
              compile_board(tree, args.output, args.dtc, "t6050-j716c", J716C_2208),
              {"/hwmon": J716C_FANS})
    if failures:
        raise SystemExit(1)
    print("PASS")


if __name__ == "__main__":
    main()
