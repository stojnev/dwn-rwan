#!/usr/bin/env python3
"""Record the rwan BLE stream to captures/run_YYYYmmdd_HHMMSS.csv

Usage:  python capture.py [seconds]      (default 100)
Press Ctrl-C to stop early - the data so far is still saved.
"""
import asyncio
import os
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # project root
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

NAME = "rwan"
OLD_NAMES = ("RPM-Meter",)   # firmware before v5.1
SVC_UUID = "a3c87500-8ed3-4bdf-8a39-a01bebede295"
CHR_UUID = "a3c87501-8ed3-4bdf-8a39-a01bebede295"
GYRO_DPS_PER_LSB = 0.0175
HDR = struct.Struct("<IB")      # first sample index, sample count
SMP = struct.Struct("<I6h")     # t_us, gx, gy, gz, ax, ay, az

rows = []
lost = 0
next_idx = None


def parse(data):
    global lost, next_idx
    first, n = HDR.unpack_from(data, 0)
    if next_idx is not None and first != next_idx:
        lost += (first - next_idx) & 0xFFFFFFFF
    next_idx = (first + n) & 0xFFFFFFFF
    for k in range(n):
        rows.append((first + k,) + SMP.unpack_from(data, HDR.size + SMP.size * k))


def on_notify(_sender, data):
    parse(bytes(data))


def save():
    if not rows:
        print("No data received - nothing saved.")
        return
    os.makedirs("captures", exist_ok=True)
    path = time.strftime("captures/run_%Y%m%d_%H%M%S.csv")
    with open(path, "w") as f:
        f.write("index,t_us,gx,gy,gz,ax,ay,az\n")
        for r in rows:
            f.write(",".join(map(str, r)) + "\n")
    print(f"\nSaved {len(rows)} samples ({lost} lost) to {path}")
    print(f"Analyse with:  python analyze.py {path}")


async def main(seconds):
    print(f"Looking for {NAME} ...")
    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: d.name in (NAME,) + OLD_NAMES or ad.local_name in (NAME,) + OLD_NAMES
        or SVC_UUID in [u.lower() for u in ad.service_uuids],
        timeout=20)
    if dev is None:
        sys.exit("Not found. Is it powered (blue LED blinking)?")
    print(f"Found {dev.name or NAME}, connecting ...")
    async with BleakClient(dev) as client:
        await client.start_notify(CHR_UUID, on_notify)
        print(f"Recording {seconds} s.  Start with the platter STOPPED for ~10 s, "
              f"then start the motor.\n")
        t0 = time.time()
        last = 0
        while time.time() - t0 < seconds and client.is_connected:
            await asyncio.sleep(1)
            recent = rows[last:]
            last = len(rows)
            if recent:
                gz = sum(abs(r[4]) for r in recent) / len(recent) * GYRO_DPS_PER_LSB
                rpm = gz / 6
            else:
                rpm = float("nan")
            print(f"\r  {time.time() - t0:5.0f} s   samples {len(rows):7d}   lost {lost:5d}"
                  f"   ~{rpm:7.3f} RPM (raw gyro)   ", end="", flush=True)
        if client.is_connected:
            await client.stop_notify(CHR_UUID)
        else:
            print("\nConnection lost.")


if __name__ == "__main__":
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 100
    try:
        asyncio.run(main(secs))
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        save()
