#!/usr/bin/env python3
"""Show rwan's on-board results, once per second, as the display would.

Usage:  python monitor.py          Ctrl-C to stop. Results are also logged to
                                   captures/results_YYYYmmdd_HHMMSS.csv
"""
import asyncio
import math
import os
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # project root
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

NAME = "rwan"
OLD_NAMES = ("RPM-Meter",)   # firmware before v5.1
SVC_UUID = "a3c87500-8ed3-4bdf-8a39-a01bebede295"
RES_UUID = "a3c87502-8ed3-4bdf-8a39-a01bebede295"
RES = struct.Struct("<BBbBHH8f")
STATES = ["stopped", "settling", "measuring", "settled", "low tilt"]
NSRC = ["none", "estimated", "stored", "measured"]

log = []
t0 = time.time()


def num(v, d, sign=False):
    if v is None or math.isnan(v):
        return "-"
    s = f"{v:+.{d}f}" if sign else f"{v:.{d}f}"
    return s.replace("-0." + "0" * d, "0." + "0" * d).replace("+0." + "0" * d, "0." + "0" * d)


def fmt(data):
    (st, flags, dec, _r, win_ds, amp_cmg,
     rpm, sig, live, wf, d_rpm, d_dev, d_live, d_wf) = RES.unpack(data)
    state = STATES[st] if st < len(STATES) else str(st)
    win, amp = win_ds / 10, amp_cmg / 100
    nsrc, kk, mov = flags & 3, bool(flags & 4), bool(flags & 8)
    state = state + (" *moving*" if mov else "")
    log.append((round(time.time() - t0, 2), state, rpm, sig, live, wf, win, amp, NSRC[nsrc], int(kk)))
    lv = ("" if kk else "~") + num(d_live, 2)
    if dec <= 0:
        return f"{state:9s} | live {lv}"
    dd = max(dec - 1, 1)
    est = " est." if nsrc == 1 else ""
    screen = (f"{num(d_rpm, dec):>7s} RPM  {num(d_dev, dd, True):>6s}%  |  live {lv}"
              f"  |  W&F {num(d_wf, 2)}%{est}")
    detail = f"({num(rpm, 4)} +-{num(sig, 4)}, {win:.0f}s, {amp:.2f}mg, noise {NSRC[nsrc]})"
    return f"{state:9s} | {screen}   {detail}"


def on_notify(_s, data):
    line = fmt(bytes(data))
    if len(log) % 2 == 0:          # the board updates its display values once per second
        print(f"{time.time() - t0:6.0f}s  {line}", flush=True)


def save():
    if not log:
        return
    os.makedirs("captures", exist_ok=True)
    path = time.strftime("captures/results_%Y%m%d_%H%M%S.csv")
    with open(path, "w") as f:
        f.write("t_s,state,rpm,sigma,rpm_live,wf_pct,window_s,amp_mg,noise_src,live_calibrated\n")
        for r in log:
            f.write(",".join(str(x) for x in r) + "\n")
    print(f"\nLogged {len(log)} results to {path}")


async def main():
    print(f"Looking for {NAME} ...")
    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: d.name in (NAME,) + OLD_NAMES or ad.local_name in (NAME,) + OLD_NAMES
        or SVC_UUID in [u.lower() for u in ad.service_uuids],
        timeout=20)
    if dev is None:
        sys.exit("Not found. Is it powered (blue LED blinking)?")
    print("Connected. Ctrl-C to stop.\n")
    async with BleakClient(dev) as client:
        await client.start_notify(RES_UUID, on_notify)
        while client.is_connected:
            await asyncio.sleep(1)
        print("\nConnection lost.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        save()
