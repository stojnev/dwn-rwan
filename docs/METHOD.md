# Measurement method

## Hardware facts that matter

| Item | Value | Consequence |
|---|---|---|
| IMU | LSM6DS3TR-C, gyro ±500 dps, accel ±2 g, both 208 Hz nominal | 45 RPM = 270 dps needs ±500; 78 RPM = 468 dps fits |
| IMU clock | internal RC — measured **+2.74 %** fast on the dev unit (213.7 Hz) | never assume the ODR: every sample is timestamped |
| Time base | nRF52840 32 MHz crystal → TIMER3 at 1 MHz | ±20–40 ppm; `sd_clock_hfclk_request()` keeps the crystal on |
| Compiler | Seeed core builds with **-Ofast** (fast-math) | `x != x` NaN tests are optimised away → bit-level NaN test |

## Pipeline (RPM TRACKER section of firmware/rwan/rwan.ino)

1. **Rotation rate** = length of the 3-axis gyro vector (offsets removed), signed by Z. Independent of how the board is tilted on the platter. (Z alone reads `ω·cos(tilt)`.)
2. **Gyro angle** θg = ∫ rate dt, using crystal time.
3. **Gravity signal:** accel X/Y minus their fixed part. The fixed part = per-revolution average of (a − g·u) plus g·u(t), where u = spin axis in the sensor frame from the gyro vector — so a board that tips during a run is followed instantly instead of a revolution late.
4. **Demodulate:** z·e^{±iθg} (both handedness options), two-stage low-pass (τ 0.5 s). Its phase ψ drifts at exactly (gyro rate − true rate).
5. **Corrected angle** θtrue = θg ∓ ψ, stored at 5 points/s for 120 s.
6. **Mean speed** = least-squares slope of θtrue over the settled window (max 60 s). Gyro scale correction k = slope(θtrue) / slope(θg).
7. **Settled window:** 2-s averages of the rate within 0.1 % (fallback 0.3 %) of the last 10 s, and no "moving" flags. Spin-up and handling are excluded.
8. **Warm-up gate:** data only collected after 2 full revolutions + 2 s (filters locked).
9. **Moving detection:** spin-axis direction (tilt) changing faster than 0.1 °/s.
10. **Live speed:** gyro rate averaged over exactly one revolution × k.
11. **Wow & flutter:** rate deviation, 2nd-order Butterworth high-pass 0.5 Hz → Nyquist (~100 Hz), rms over 10 s, gyro noise floor subtracted in quadrature, × 0.9 (sine average/rms) → NAB-style "average deviation". Noise floor: measured while still (median of 5 s), else stored, else estimated from the 20 Hz–Nyquist band × 1.28.
12. **Display values:** decimals from σ (1 → 2 at σ<0.02, → 3 at σ<0.002, with hysteresis), value hysteresis 0.6 LSB, updated once per second. Deviation % with 2 decimals once the RPM shows 2 or more, else 1.
13. **Stopping:** the 1 s average rate fell more than 0.5 % against the 1 s average 2 s earlier (held until the drop is under 0.1 %) → state *stopping*, display values blanked immediately (also on *stopped*), the mean is not updated with run-down data.

## Calibration memory (flash, `/rpmcal.bin`, version 2)

Noise floor, full/high-band ratio, gyro scale k (3-axis), gyro offsets X/Y/Z, with an FNV-1a check. Written only after 10 s still, on a >25 % noise / >0.05 % scale change, max every 10 min.

## Standards reference

NAB Disc Standard 1964: reproducing turntable mean speed ±0.3 %, recording ±0.1 %; strobe drift limits per minute (≡ those tolerances over 60 s); start-up within 120° rotation; wow & flutter average deviation 0.5–200 Hz, ≤0.04 % recording / ≤0.1 % reproducing.

Modern weighted W&F (IEC/DIN/AES6, ~4 Hz-peaked weighting) not implemented yet.

## Known limits

- Precision ∝ platter tilt signal: 0.2° tilt → ±0.0015 % in 60 s; 0.01° → about ±0.1 % in 60s (state *low tilt* below 0.15 mg).
- The device measures **its own** rotation: it must turn rigidly with the platter.
- W&F band currently ends at ~100 Hz (208 Hz sampling); NAB specifies 200 Hz → needs 833 Hz ODR.
- During spinning the gyro's high band shows 15–35 % extra energy (mechanical vibration), so the in-run noise estimate reads W&F ~2 % low.