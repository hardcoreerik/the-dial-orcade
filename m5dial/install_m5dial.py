#!/usr/bin/env python3
"""
THE DIAL ORCADE installer for the M5Stack M5Dial.

Flashes the launcher plus all eight games onto an M5Dial
(ESP32-S3FN8, 8MB flash, no PSRAM, round 240x240 display,
rotary encoder with push button, piezo buzzer).

This is NOT the Guition knob build. The knob installer is
../install.py and its bins will not work here: different chip
(ESP32-S3 vs ESP32-S31), different flash size (8MB vs 16MB),
different partition map, bootloader at 0x0 instead of 0x2000.

Works on Windows, macOS, and Linux with Python 3.8+.
Only dependency is esptool, and this script offers to pip install it.

Examples:
  python install_m5dial.py                 find the Dial, confirm, flash
  python install_m5dial.py --port COM33    Windows, explicit port
                                           (COM33 was the bench unit;
                                           yours will differ)
  python install_m5dial.py --port /dev/ttyACM0
  python install_m5dial.py --dry-run       print the plan, touch nothing
  python install_m5dial.py --skip-games    launcher + partition table only
  python install_m5dial.py --dir C:\\bins   use local .bin files

Bins are taken from --dir first (default: next to this script).
Local build-output names are accepted too (m5dial_launcher.bin,
m5dial_elfoffroad.bin, bootloader.bin, partition-table.bin,
ota_data_initial.bin, ...). Anything missing is downloaded from
the m5dial-v1.0 GitHub release when that release is published.
If a SHA256SUMS.txt is present locally or on the release, hashes
are verified and a mismatch refuses to flash. No sums file is
fine too: verification is optional, never silently skipped when
sums are available.

WARNING: flashing overwrites the factory M5Dial firmware
(M5Dial demo / RFID / RTC apps). Back it up first if you want a
way back, e.g. esptool read_flash. Saves/settings in NVS are not
erased by this installer.
"""

import argparse
import glob
import hashlib
import os
import platform
import re
import shutil
import subprocess
import sys
import urllib.request

RELEASE_BASE = (
    "https://github.com/hardcoreerik/the-dial-orcade"
    "/releases/download/m5dial-v1.0/"
)

# (offset, release asset filename, label, [local build-output names])
# Offsets come from partitions.csv (identical in every project):
# factory 0x20000/0x100000 launcher, ota_0..7 0xC0000 each from 0x120000.
CORE_FILES = [
    ("0x0", "m5dial-bootloader-0x0.bin", "bootloader",
     ["bootloader.bin"]),
    ("0x8000", "m5dial-partition-table-0x8000.bin",
     "partition table (8 slots)", ["partition-table.bin"]),
    ("0x10000", "m5dial-ota-data-initial-0x10000.bin",
     "otadata (boots launcher)", ["ota_data_initial.bin"]),
    ("0x20000", "m5dial-launcher-factory-0x20000.bin",
     "THE DIAL ORCADE launcher", ["m5dial_launcher.bin"]),
]

GAME_FILES = [
    ("0x120000", "m5dial-slot1-elfoffroad-ota0-0x120000.bin",
     "ElfOffRoad", ["m5dial_elfoffroad.bin"]),
    ("0x1E0000", "m5dial-slot2-ringwarden-ota1-0x1E0000.bin",
     "RINGWARDEN", ["m5dial_ringwarden.bin"]),
    ("0x2A0000", "m5dial-slot3-signal-hunter-ota2-0x2A0000.bin",
     "SIGNAL HUNTER (SIM only)", ["m5dial_signal_hunter.bin"]),
    ("0x360000", "m5dial-slot4-vaultbreaker-ota3-0x360000.bin",
     "VAULTBREAKER", ["m5dial_vaultbreaker.bin"]),
    ("0x420000", "m5dial-slot5-ringbreak-ota4-0x420000.bin",
     "RINGBREAK", ["m5dial_ringbreak.bin"]),
    ("0x4E0000", "m5dial-slot6-tubefall-ota5-0x4E0000.bin",
     "TUBEFALL", ["m5dial_tubefall.bin"]),
    ("0x5A0000", "m5dial-slot7-spaghetti-smith-ota6-0x5A0000.bin",
     "SPAGHETTI SMITH", ["m5dial_spaghetti.bin"]),
    ("0x660000", "m5dial-slot8-grand-theft-dial-ota7-0x660000.bin",
     "GRAND THEFT DIAL", ["m5dial_gta7.bin"]),
]

SUMS_FILE = "SHA256SUMS.txt"
EXPECTED_CHIP = "esp32s3"
EXPECTED_FLASH = "8MB"


def say(msg=""):
    print(msg, flush=True)


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def find_esptool():
    """Return a command list for esptool, or None."""
    try:
        r = subprocess.run(
            [sys.executable, "-m", "esptool", "version"],
            capture_output=True, text=True, timeout=30,
        )
        if r.returncode == 0:
            return [sys.executable, "-m", "esptool"]
    except Exception:
        pass
    for name in ("esptool.py", "esptool"):
        exe = shutil.which(name)
        if exe:
            return [exe]
    return None


def ensure_esptool(dry_run):
    cmd = find_esptool()
    if cmd:
        return cmd
    say("esptool is not installed. It is the official ESP flashing tool.")
    if dry_run:
        say("Dry run: would offer to run: "
            + sys.executable + " -m pip install esptool")
        return [sys.executable, "-m", "esptool"]
    answer = input("Install it now with pip? [y/N] ").strip().lower()
    if answer not in ("y", "yes"):
        say("No esptool, no flash. Install it with:")
        say("  " + sys.executable + " -m pip install esptool")
        sys.exit(1)
    r = subprocess.run([sys.executable, "-m", "pip", "install", "esptool"])
    if r.returncode != 0:
        say("pip install failed. Try it manually, then rerun this script.")
        sys.exit(1)
    cmd = find_esptool()
    if not cmd:
        say("esptool installed but not found. Open a new terminal and retry.")
        sys.exit(1)
    return cmd


def candidate_ports():
    system = platform.system()
    ports = []
    try:
        from serial.tools import list_ports  # pyserial, ships with esptool
        ports = [p.device for p in list_ports.comports()]
    except Exception:
        pass
    if not ports:
        if system == "Windows":
            try:
                import winreg
                key = winreg.OpenKey(
                    winreg.HKEY_LOCAL_MACHINE,
                    r"HARDWARE\DEVICEMAP\SERIALCOMM",
                )
                i = 0
                while True:
                    try:
                        ports.append(winreg.EnumValue(key, i)[1])
                        i += 1
                    except OSError:
                        break
            except Exception:
                pass
        elif system == "Darwin":
            ports = sorted(glob.glob("/dev/cu.usbmodem*")
                           + glob.glob("/dev/cu.usbserial*"))
        else:
            ports = sorted(glob.glob("/dev/ttyACM*")
                           + glob.glob("/dev/ttyUSB*"))
    seen = set()
    out = []
    for p in ports:
        if p not in seen:
            seen.add(p)
            out.append(p)
    return out


def pick_port(explicit):
    if explicit:
        return explicit
    ports = candidate_ports()
    if not ports:
        say("No serial ports found. Plug in the M5Dial with a data")
        say("USB-C cable and check it enumerates as a serial port.")
        sys.exit(1)
    if len(ports) == 1:
        say("Found one serial port: " + ports[0])
        return ports[0]
    say("Serial ports found:")
    for i, p in enumerate(ports, 1):
        say("  %d) %s" % (i, p))
    while True:
        choice = input("Which one is the M5Dial? [1-%d] " % len(ports)).strip()
        if choice.isdigit() and 1 <= int(choice) <= len(ports):
            return ports[int(choice) - 1]
        say("Pick a number from the list, or Ctrl+C to bail.")


def download(name, dest):
    url = RELEASE_BASE + name
    say("Downloading " + name + " ...")
    req = urllib.request.Request(
        url, headers={"User-Agent": "dial-orcade-m5dial-installer"})
    with urllib.request.urlopen(req) as resp, open(dest, "wb") as out:
        shutil.copyfileobj(resp, out)


def gather_files(wanted, workdir, dry_run):
    """Resolve every wanted bin locally or by download.

    Returns a list of paths parallel to wanted. A release-named file
    in workdir wins; a local build-output name is next; otherwise
    the release asset is downloaded into workdir.
    """
    paths = []
    for offset, name, label, alts in wanted:
        found = None
        for cand in [name] + alts:
            local = os.path.join(workdir, cand)
            if os.path.isfile(local) and os.path.getsize(local) > 0:
                found = local
                break
        if found:
            if os.path.basename(found) != name:
                say("  using local build output %s for %s"
                    % (os.path.basename(found), label))
            paths.append(found)
        elif dry_run:
            say("  would download %s (%s at %s)" % (name, label, offset))
            paths.append(os.path.join(workdir, name))
        else:
            dest = os.path.join(workdir, name)
            try:
                download(name, dest)
            except Exception as e:
                say("Could not download %s (%s)." % (name, e))
                say("The m5dial-v1.0 release may not be published yet.")
                say("Build the projects (see README.md) and put the")
                say(".bin files next to this script or pass --dir.")
                sys.exit(1)
            paths.append(dest)
    return paths


def load_sums(workdir, dry_run):
    """SHA256SUMS.txt is optional. Returns {filename: hexdigest}."""
    local = os.path.join(workdir, SUMS_FILE)
    if not os.path.isfile(local) and not dry_run:
        try:
            download(SUMS_FILE, local)
        except Exception:
            say("No SHA256SUMS.txt available, skipping hash verification.")
            return {}
    if not os.path.isfile(local):
        return {}
    sums = {}
    with open(local) as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 2:
                sums[os.path.basename(parts[-1].lstrip("*"))] = parts[0].lower()
    return sums


def verify_hashes(wanted, paths, sums):
    if not sums:
        return
    bad = []
    for (offset, name, label, alts), path in zip(wanted, paths):
        expected = sums.get(name) or sums.get(os.path.basename(path))
        if not expected:
            say("  no hash listed for " + name + ", skipping")
            continue
        actual = sha256_of(path)
        if actual == expected:
            say("  hash OK  " + os.path.basename(path))
        else:
            bad.append(os.path.basename(path))
            say("  HASH MISMATCH  " + os.path.basename(path))
    if bad:
        say("Refusing to flash files that fail hash verification: "
            + ", ".join(bad))
        say("Delete them and rerun to download fresh copies.")
        sys.exit(1)


def check_chip(esptool, port, baud):
    """Verify ESP32-S3 + 8MB flash on port. Returns the MAC string.

    esptool is invoked with --chip esp32s3, so a different chip
    (e.g. the ESP32-S31 Guition knob) fails here instead of
    getting an 8MB S3 image written to it. flash_id also reports
    the detected flash size, which must be exactly 8MB.
    """
    cmd = esptool + ["--chip", EXPECTED_CHIP, "--port", port,
                     "--baud", str(baud), "flash_id"]
    say("Checking the chip on " + port + " ...")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    out = (r.stdout or "") + (r.stderr or "")
    if r.returncode != 0:
        say(out.strip())
        say("That port did not answer as an ESP32-S3.")
        say("Check the cable and port. Do not point this installer")
        say("at the Guition knob; that is ../install.py territory.")
        sys.exit(1)
    m = re.search(r"MAC:\s*([0-9a-fA-F:]{17})", out)
    mac = m.group(1).lower() if m else "unknown"
    size = None
    m = re.search(r"[Dd]etected flash size:\s*([0-9]+)\s*MB", out)
    if m:
        size = m.group(1) + "MB"
    if size != EXPECTED_FLASH:
        say(out.strip())
        say("Flash size check failed: expected %s, detected %s."
            % (EXPECTED_FLASH, size or "unknown"))
        say("Refusing to flash. This image set is for the 8MB M5Dial.")
        sys.exit(1)
    say("Chip answered: ESP32-S3, %s flash. MAC: %s" % (size, mac))
    say("Confirm that MAC is your M5Dial before typing FLASH.")
    return mac


def main():
    ap = argparse.ArgumentParser(
        description="Install THE DIAL ORCADE on an M5Stack M5Dial "
                    "(ESP32-S3, 8MB).")
    ap.add_argument("--port", help="serial port (COM33, /dev/ttyACM0, "
                                   "/dev/cu.usbmodemXXXX). Auto-detected "
                                   "if omitted.")
    ap.add_argument("--baud", type=int, default=460800,
                    help="flash baud rate (default 460800; try 230400 "
                         "or 115200 if flashing is flaky)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the plan and exit without touching "
                         "the device")
    ap.add_argument("--skip-games", action="store_true",
                    help="flash bootloader, partitions, otadata, and "
                         "launcher only")
    ap.add_argument("--dir", default=os.path.dirname(os.path.abspath(__file__)),
                    help="folder holding the .bin files (default: next "
                         "to this script). Missing files download from "
                         "the m5dial-v1.0 GitHub release when published.")
    args = ap.parse_args()

    wanted = list(CORE_FILES)
    if not args.skip_games:
        wanted += GAME_FILES

    say("=" * 62)
    say("  THE DIAL ORCADE installer - M5Dial edition")
    say("  Eight games. One dial. One button.")
    say("=" * 62)
    say("Target: M5Stack M5Dial (ESP32-S3FN8, 8MB flash, no PSRAM)")
    say("WARNING: this overwrites the factory M5Dial firmware.")
    say("Back it up first if you want a way back.")
    say("Heads up: audio is the piezo buzzer. ElfOffRoad has no")
    say("Bluetooth on this build and Signal Hunter is SIM only.")
    say()
    say("Flash plan (%s, %d baud):" % (platform.system(), args.baud))
    for offset, name, label, alts in wanted:
        say("  %-9s %-46s %s" % (offset, name, label))
    say()

    esptool = ensure_esptool(args.dry_run)
    paths = gather_files(wanted, args.dir, args.dry_run)
    sums = load_sums(args.dir, args.dry_run)
    if not args.dry_run:
        verify_hashes(wanted, paths, sums)

    if args.dry_run:
        port = args.port or "(auto-detect)"
        say()
        say("Dry run: would verify ESP32-S3 + 8MB flash and MAC on "
            + port + ",")
        say("ask you to type FLASH, then write %d files with esptool."
            % len(wanted))
        say("Nothing was touched. The Dial is safe. This time.")
        return 0

    port = pick_port(args.port)
    mac = check_chip(esptool, port, args.baud)

    say()
    say("Ready to flash %d files to the M5Dial at %s (MAC %s)."
        % (len(wanted), port, mac))
    say("This replaces the factory firmware and all game slots.")
    say("Saves/settings in NVS are not erased.")
    confirm = input("Type FLASH to proceed, anything else to cancel: ")
    if confirm.strip() != "FLASH":
        say("Cancelled. Nothing written.")
        return 1

    cmd = esptool + [
        "--chip", EXPECTED_CHIP,
        "--port", port,
        "--baud", str(args.baud),
        "write_flash",
        "--flash-mode", "qio",
        "--flash-freq", "80m",
        "--flash-size", "8MB",
    ]
    for (offset, name, label, alts), path in zip(wanted, paths):
        cmd += [offset, path]

    say()
    say("Flashing. Keep the cable still, this takes a minute...")
    r = subprocess.run(cmd)
    if r.returncode != 0:
        say()
        say("Flash failed. Common fixes:")
        say("  - try --baud 230400 or --baud 115200")
        say("  - close anything else holding the serial port")
        say("  - use a data USB-C cable, straight into the computer")
        return r.returncode

    say()
    say("Done. Power cycle the M5Dial and THE DIAL ORCADE launcher")
    say("should greet you. Twist to pick, press to play.")
    say("Hold the button (or touch) at power on to return to the")
    say("launcher from a game.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
