#!/usr/bin/env python3
"""Generate the INAV Cloud Build catalog JSON from the source tree.

Tags are the features that src/main/target/common.h defines only inside an
"#ifndef CLOUD_BUILD" block: a cloud build (-DCLOUD_BUILD) leaves them off and
the service turns the selected ones on with -D<KEY>.

Targets are the names passed to target_*() in src/main/target/*/CMakeLists.txt.

Examples:
    src/utils/gen_cloud_build_catalog.py -o catalog.json
    src/utils/gen_cloud_build_catalog.py --name 10.0.0 --git-ref 10.0.0 --status ready
    src/utils/gen_cloud_build_catalog.py --build-only -o build.json
"""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TARGET_DIR = ROOT / "src" / "main" / "target"
COMMON_H = TARGET_DIR / "common.h"

# Heading a tag is listed under, picked by the longest matching key prefix.
GROUPS = {
    "USE_RANGEFINDER_": "Rangefinder",
    "USE_OPFLOW_": "Optical flow",
    "USE_PITOT_": "Airspeed sensor",
}
DEFAULT_GROUP = "Other"

# Text shown to users. A key missing here gets a description made from its name.
DESCRIPTIONS = {
    "USE_RANGEFINDER_MSP": "MSP rangefinder",
    "USE_RANGEFINDER_BENEWAKE": "Benewake TFmini / TF-Luna (serial)",
    "USE_RANGEFINDER_VL53L0X": "VL53L0X (I2C)",
    "USE_RANGEFINDER_VL53L1X": "VL53L1X (I2C)",
    "USE_RANGEFINDER_US42": "MaxBotix US-42 sonar (I2C)",
    "USE_RANGEFINDER_TOF10120_I2C": "TOF10120 (I2C)",
    "USE_RANGEFINDER_TERARANGER_EVO_I2C": "TeraRanger Evo (I2C)",
    "USE_RANGEFINDER_USD1_V0": "Aerotenna uSD1 / NRA15 radar (serial)",
    "USE_RANGEFINDER_NANORADAR": "NanoRadar NRA15/NRA24 (serial)",
    "USE_OPFLOW_CXOF": "CXOF optical flow (serial)",
    "USE_OPFLOW_MSP": "MSP optical flow",
    "USE_PITOT_ADC": "Analog airspeed sensor (ADC)",
    "USE_PITOT_MS4525": "MS4525 (I2C)",
    "USE_PITOT_MS5525": "MS5525 (I2C)",
    "USE_PITOT_MSP": "MSP airspeed sensor",
    "USE_PITOT_DLVR": "DLVR-L10D (I2C)",
    "USE_PITOT_VIRTUAL": "Virtual airspeed (estimated from GPS and wind)",
}

# target_*() families the cloud service can build with its ARM toolchain.
# Anything else (SITL, RP2350) is listed but disabled.
BUILDABLE_PREFIXES = ("target_stm32", "target_at32")

DIRECTIVE_RE = re.compile(r"^\s*#\s*(\w+)\s*(.*?)\s*$")
TARGET_CALL_RE = re.compile(r"\b(target_\w+)\s*\(\s*([A-Za-z0-9_]+)([^)]*)\)")
KEY_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]{0,63}$")
TARGET_NAME_RE = re.compile(r"^[A-Za-z0-9_]{1,64}$")


def strip_c_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def parse_cloud_tags(path):
    """Return the macros defined inside '#ifndef CLOUD_BUILD' blocks, in file order."""
    tags = []
    stack = []  # True for the frames opened by '#ifndef CLOUD_BUILD'
    for line in strip_c_comments(path.read_text()).splitlines():
        m = DIRECTIVE_RE.match(line)
        if not m:
            continue
        directive, rest = m.groups()
        if directive in ("if", "ifdef", "ifndef"):
            stack.append(directive == "ifndef" and rest == "CLOUD_BUILD")
        elif directive in ("else", "elif"):
            if stack and stack[-1]:
                sys.exit(f"{path}: #{directive} on an '#ifndef CLOUD_BUILD' block is not supported")
        elif directive == "endif":
            if not stack:
                sys.exit(f"{path}: unbalanced #endif")
            stack.pop()
        elif directive == "define" and any(stack):
            parts = rest.split(None, 1)
            name = parts[0]
            if len(parts) > 1:
                # the service passes -D<KEY> only, a tag cannot carry a value
                sys.exit(f"{path}: {name} has a value, it cannot be a cloud build tag")
            if "(" in name or not KEY_RE.match(name):
                sys.exit(f"{path}: {name} is not usable as a tag key")
            if name not in tags:
                tags.append(name)
    if stack:
        sys.exit(f"{path}: unterminated #if block")
    return tags


def describe(key):
    if key in DESCRIPTIONS:
        return DESCRIPTIONS[key]
    for prefix in sorted(GROUPS, key=len, reverse=True):
        if key.startswith(prefix):
            return key[len(prefix):].replace("_", " ")
    return key[4:].replace("_", " ") if key.startswith("USE_") else key


def group_of(key):
    for prefix in sorted(GROUPS, key=len, reverse=True):
        if key.startswith(prefix):
            return GROUPS[prefix]
    return DEFAULT_GROUP


def parse_targets():
    """Return [(name, cmake function, skip_releases, directory)] sorted by name."""
    targets = {}
    for cmake_file in sorted(TARGET_DIR.glob("*/CMakeLists.txt")):
        text = re.sub(r"#[^\n]*", "", cmake_file.read_text())
        for func, name, args in TARGET_CALL_RE.findall(text):
            if not TARGET_NAME_RE.match(name):
                sys.exit(f"{cmake_file}: target name {name!r} does not fit the catalog format")
            if name in targets:
                sys.exit(f"{cmake_file}: target {name} is declared twice")
            skip = "SKIP_RELEASES" in args.split()
            targets[name] = (name, func, skip, cmake_file.parent)
    return [targets[name] for name in sorted(targets)]


def tags_forced_by_target(directory, tags):
    """Tags a target.h defines itself: the cloud build could not switch those off."""
    header = directory / "target.h"
    if not header.exists():
        return []
    text = strip_c_comments(header.read_text())
    return [t for t in tags if re.search(r"^\s*#\s*define\s+" + t + r"\b", text, flags=re.M)]


def project_version():
    m = re.search(r"project\(\s*INAV\s+VERSION\s+([0-9.]+)", (ROOT / "CMakeLists.txt").read_text())
    if not m:
        sys.exit("cannot read the INAV version from CMakeLists.txt")
    return m.group(1)


def head_commit():
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        sys.exit("cannot resolve HEAD, pass --git-ref")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", help="build name shown to users (default: version from CMakeLists.txt)")
    ap.add_argument("--git-ref", help="tag, branch or full commit SHA (default: SHA of HEAD)")
    ap.add_argument("--status", choices=("draft", "ready", "disabled"), default="draft")
    ap.add_argument("--no-defaults", action="store_true",
                    help="offer every tag unselected instead of selected")
    ap.add_argument("--include-skipped", action="store_true",
                    help="enable targets marked SKIP_RELEASES instead of listing them disabled")
    ap.add_argument("--build-only", action="store_true",
                    help="write the single-build file (tags and targets only)")
    ap.add_argument("-o", "--output", help="output file (default: stdout)")
    args = ap.parse_args()

    tags = parse_cloud_tags(COMMON_H)
    if not tags:
        sys.exit(f"{COMMON_H}: no '#ifndef CLOUD_BUILD' features found")

    build_tags = [{"key": key, "default": not args.no_defaults} for key in tags]

    targets = []
    disabled = 0
    for name, func, skip, directory in parse_targets():
        forced = tags_forced_by_target(directory, tags)
        if forced:
            print(f"warning: {name}: target.h defines {', '.join(forced)}, "
                  "the cloud build cannot switch it off", file=sys.stderr)
        buildable = func.startswith(BUILDABLE_PREFIXES)
        if not buildable or (skip and not args.include_skipped):
            targets.append({"name": name, "enabled": False})
            disabled += 1
        else:
            targets.append(name)

    build = {"tags": build_tags, "targets": targets}
    if args.build_only:
        doc = build
    else:
        doc = {
            "tags": [{"key": key, "description": describe(key), "group": group_of(key)} for key in tags],
            "builds": [{
                "name": args.name or project_version(),
                "gitRef": args.git_ref or head_commit(),
                "status": args.status,
                **build,
            }],
        }

    text = json.dumps(doc, indent=2) + "\n"
    if args.output:
        Path(args.output).write_text(text)
    else:
        sys.stdout.write(text)
    print(f"{len(tags)} tags, {len(targets)} targets ({disabled} disabled)", file=sys.stderr)


if __name__ == "__main__":
    main()
