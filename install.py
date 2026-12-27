#!/usr/bin/env python3
"""
THE DIAL ORCADE installer.

Flashes the launcher plus all eight games onto a Guition JC3636F118C puck
(ESP32-S31, round 360x360 display, one big knob, no buttons).

Works on Windows, macOS, and Linux with Python 3.8+.
Only dependency is esptool, and this script offers to pip install it for you.

Examples:
  python install.py                 find the puck, confirm, flash everything
  python install.py --port COM19    Windows, explicit port
  python install.py --port /dev/ttyACM0
  python install.py --dry-run       print the plan, touch nothing
  python install.py --skip-games    launcher and partition table only

WARNING: flashing overwrites the factory firmware. There is no public
factory image for this puck. Back yours up first if you want a way back.
Also: this puck has no built in speaker. Audio is the 3.5mm jack and
Bluetooth. Silence from the enclosure is normal, not a bad flash.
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
    "/releases/download/v1.0/"
)

# (offset, asset filename, label). Offsets come from partitions.csv.
CORE_FILES = [
    ("0x2000", "bootloader-0x2000.bin", "bootloader"),
    ("0x8000", "partition-table-0x8000.bin", "partition table (8 slots)"),
    ("0x10000", "ota-data-initial-0x10000.bin", "otadata (boots launcher)"),
    ("0x20000", "launcher-factory-0x20000.bin", "THE DIAL ORCADE launcher"),
]

GAME_FILES = [
    ("0x120000", "slot1-elfoffroad-ota0-0x120000.bin", "ElfOffRoad"),
    ("0x2A0000", "slot2-ringwarden-ota1-0x2A0000.bin", "RINGWARDEN"),
    ("0x420000", "slot3-signal-hunter-ota2-0x420000.bin", "SIGNAL HUNTER"),
    ("0x5A0000", "slot4-vaultbreaker-ota3-0x5A0000.bin", "VAULTBREAKER"),
    ("0x720000", "slot5-ringbreak-ota4-0x720000.bin", "RINGBREAK"),
    ("0x8A0000", "slot6-tubefall-ota5-0x8A0000.bin", "TUBEFALL"),
    ("0xA20000", "slot7-spaghetti-smith-ota6-0xA20000.bin", "SPAGHETTI SMITH"),
    ("0xBA0000", "slot8-grand-theft-dial-ota7-0xBA0000.bin", "Grand Theft Dial"),
]

SUMS_FILE = "SHA256SUMS.txt"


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
    # De-duplicate, keep order.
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
        say("No serial ports found. Plug in the puck with a data USB-C cable.")
        say("Tip: if it does not show up, flip the USB-C plug 180 degrees.")
        say("Orientation matters on this puck. Really.")
        sys.exit(1)
    if len(ports) == 1:
        say("Found one serial port: " + ports[0])
        return ports[0]
    say("Serial ports found:")
    for i, p in enumerate(ports, 1):
        say("  %d) %s" % (i, p))
    while True:
        choice = input("Which one is the puck? [1-%d] " % len(ports)).strip()
        if choice.isdigit() and 1 <= int(choice) <= len(ports):
            return ports[int(choice) - 1]
        say("Pick a number from the list, or Ctrl+C to bail.")


def download(name, dest):
    url = RELEASE_BASE + name
    say("Downloading " + name + " ...")
    req = urllib.request.Request(url, headers={"User-Agent": "dial-orcade-installer"})
    with urllib.request.urlopen(req) as resp, open(dest, "wb") as out:
        shutil.copyfileobj(resp, out)


def gather_files(wanted, workdir, dry_run):
    """Make sure every wanted bin exists locally. Returns list of paths."""
    paths = []
    for offset, name, label in wanted:
        local = os.path.join(workdir, name)
        if os.path.isfile(local) and os.path.getsize(local) > 0:
            paths.append(local)
        elif dry_run:
            say("  would download %s (%s at %s)" % (name, label, offset))
            paths.append(local)
        else:
            download(name, local)
            paths.append(local)
    return paths


def load_sums(workdir, dry_run):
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
    for (offset, name, label), path in zip(wanted, paths):
        expected = sums.get(name)
        if not expected:
            say("  no hash listed for " + name + ", skipping")
            continue
        actual = sha256_of(path)
        if actual == expected:
            say("  hash OK  " + name)
        else:
            bad.append(name)
            say("  HASH MISMATCH  " + name)
    if bad:
        say("Refusing to flash files that fail hash verification: "
            + ", ".join(bad))
        say("Delete them and rerun to download fresh copies.")
        sys.exit(1)


def read_mac(esptool, port, baud):
    """Verify the chip answers as esp32s31 and return its MAC string."""
    cmd = esptool + ["--chip", "esp32s31", "--port", port,
                     "--baud", str(baud), "read_mac"]
    say("Checking the chip on " + port + " ...")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    out = (r.stdout or "") + (r.stderr or "")
    if r.returncode != 0:
        say(out.strip())
        say("That port did not answer as an ESP32-S31.")
        say("Check the cable, flip the USB-C plug, and confirm the port.")
        sys.exit(1)
    m = re.search(r"MAC:\s*([0-9a-fA-F:]{17})", out)
    mac = m.group(1).lower() if m else "unknown"
    say("Chip answered. MAC: " + mac)
    return mac


def main():
    ap = argparse.ArgumentParser(
        description="Install THE DIAL ORCADE on a Guition JC3636F118C puck.")
    ap.add_argument("--port", help="serial port (COM19, /dev/ttyACM0, "
                                   "/dev/cu.usbmodemXXXX). Auto-detected "
                                   "if omitted.")
    ap.add_argument("--baud", type=int, default=230400,
                    help="flash baud rate (default 230400, proven on "
                         "this puck; 460800 was flaky)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the plan and exit without touching "
                         "the device")
    ap.add_argument("--skip-games", action="store_true",
                    help="flash bootloader, partitions, otadata, and "
                         "launcher only")
    ap.add_argument("--dir", default=os.path.dirname(os.path.abspath(__file__)),
                    help="folder holding the .bin files (default: next "
                         "to this script). Missing files download from "
                         "the v1.0 GitHub release.")
    args = ap.parse_args()

    wanted = list(CORE_FILES)
    if not args.skip_games:
        wanted += GAME_FILES

    say("=" * 62)
    say("  THE DIAL ORCADE installer")
    say("  Eight games. One knob. Zero buttons.")
    say("=" * 62)
    say("Target: Guition JC3636F118C (ESP32-S31 round puck)")
    say("WARNING: this overwrites the factory firmware. There is no")
    say("public factory image for this puck. Back yours up first if")
    say("you want a way back.")
    say("Heads up: the puck has no built in speaker. Audio comes from")
    say("the 3.5mm jack and Bluetooth.")
    say()
    say("Flash plan (%s, %d baud):" % (platform.system(), args.baud))
    for offset, name, label in wanted:
        say("  %-9s %-42s %s" % (offset, name, label))
    say()

    esptool = ensure_esptool(args.dry_run)
    paths = gather_files(wanted, args.dir, args.dry_run)
    sums = load_sums(args.dir, args.dry_run)
    if not args.dry_run:
        verify_hashes(wanted, paths, sums)

    if args.dry_run:
        port = args.port or "(auto-detect)"
        say()
        say("Dry run: would verify chip and MAC on " + port + ",")
        say("ask you to type FLASH, then write %d files with esptool."
            % len(wanted))
        say("Nothing was touched. The puck is safe. This time.")
        return 0

    port = pick_port(args.port)
    mac = read_mac(esptool, port, args.baud)

    say()
    say("Ready to flash %d files to the puck at %s (MAC %s)."
        % (len(wanted), port, mac))
    say("This replaces the factory firmware and all game slots.")
    say("Saves in NVS are not erased.")
    confirm = input("Type FLASH to proceed, anything else to cancel: ")
    if confirm.strip() != "FLASH":
        say("Cancelled. Nothing written.")
        return 1

    cmd = esptool + [
        "--chip", "esp32s31",
        "--port", port,
        "--baud", str(args.baud),
        "write_flash",
        "--flash-mode", "dio",
        "--flash-freq", "80m",
        "--flash-size", "16MB",
    ]
    for (offset, name, label), path in zip(wanted, paths):
        cmd += [offset, path]

    say()
    say("Flashing. Keep the cable still, this takes a minute...")
    r = subprocess.run(cmd)
    if r.returncode != 0:
        say()
        say("Flash failed. Common fixes:")
        say("  - flip the USB-C plug 180 degrees and retry")
        say("  - try --baud 115200")
        say("  - close anything else holding the serial port")
        return r.returncode

    say()
    say("Done. Power cycle the puck and THE DIAL ORCADE launcher")
    say("should greet you. Twist to pick, tap to play.")
    say("Hold touch at power on to return to the launcher from a game.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
