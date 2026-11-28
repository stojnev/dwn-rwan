// ===================== RPM TRACKER v3.5 (pure C++, no Arduino calls) =====================
// Second tab of the rwan sketch. Also compiled on its own by test/test_tracker.cpp.
#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>
// Gyro angle, corrected by the once-per-revolution gravity (tilt) signal.
//  - Mean speed : slope of corrected angle over the settled window, max 60 s (NAB strobe: drift per minute)
//  - Live       : gyro speed averaged over exactly one platter revolution, calibrated
//  - Wow&flutter: deviation 0.5 Hz .. Nyquist, gyro noise floor removed, NAB-style average value
//  - Display    : digits follow the uncertainty, hysteresis, updated once per second

#define TR_GYRO_DPS   0.0175          // dps per LSB (+/-500 dps)
#define TR_ACC_G      0.061e-3        // g per LSB (+/-2 g)
#define TR_D2R        0.017453292519943295
#define TR_TWO_PI     6.283185307179586
#define TR_TAU_MEAN   5.0             // accel mean removal (s)
#define TR_TAU_LP     0.5             // phasor low-pass, 2 stages (s)
#define TR_DEC        0.2             // decimation step (s)
#define TR_P1         5               // decimated points per second
#define TR_BUF_N      600             // 120 s history (settling search)
#define TR_MEAN_MAX   60.0            // mean-speed window cap (s)
#define TR_SPIN_DPS   60.0            // spinning above 10 RPM
#define TR_STILL_DPS  20.0
#define TR_MIN_AMP_G  0.15e-3         // tilt signal needed (g)
#define TR_WF_HP_HZ   0.5             // wow & flutter lower band edge
#define TR_WF_BLOCKS  10              // W&F averaging: last 10 x 1 s
#define TR_NF_HP_HZ   20.0            // high band used to estimate gyro noise while spinning
#define TR_TILT_RATE  0.1             // deg/s: faster tilt change = device moving on the platter
#define TR_NF_RATIO   1.28            // default full-band / high-band noise energy (measured, LSM6DS3TR-C @208 Hz)
// NaN test that survives -Ofast / -ffast-math (the Seeed core compiles with -Ofast)
static inline bool trIsNanF(float v)  { uint32_t u; memcpy(&u, &v, 4); return (u & 0x7F800000u) == 0x7F800000u && (u & 0x007FFFFFu); }
static inline bool trIsNanD(double v) { uint64_t u; memcpy(&u, &v, 8); return (u & 0x7FF0000000000000ull) == 0x7FF0000000000000ull && (u & 0x000FFFFFFFFFFFFFull); }
static inline bool TR_ISNAN(float v)  { return trIsNanF(v); }
static inline bool TR_ISNAN(double v) { return trIsNanD(v); }

enum TrNoiseSrc : uint8_t { TR_NF_NONE = 0, TR_NF_ESTIMATED = 1, TR_NF_STORED = 2, TR_NF_MEASURED = 3 };
enum TrState : uint8_t { TR_STOPPED = 0, TR_SETTLING = 1, TR_MEASURING = 2, TR_SETTLED = 3, TR_LOW_TILT = 4 };

struct TrResult {
  double  t;          // s since start
  uint8_t state;
  float   rpm_live;   // one-revolution average, calibrated
  float   rpm;        // mean speed (<= 60 s), NAN if not yet available
  float   sigma;      // approx 1-sigma of rpm, NAN if n/a
  float   window;     // s of data in the mean
  float   amp_mg;     // tilt signal
  float   k;          // gyro scale correction
  float   wf_pct;     // wow & flutter, average value in %, NAN if n/a
  uint8_t noise_src;  // TrNoiseSrc used for the W&F figure
  bool    k_known;    // live value calibrated (from this run or from memory)
  bool    moving;     // device moving / tilting on the platter right now
  float   nominal;    // nearest nominal speed
  // display values (updated once per second, hysteresis)
  int8_t  disp_dec;   // decimals for rpm (0 = nothing to show)
  float   disp_rpm;
  float   disp_dev;   // % deviation from nominal, shown with disp_dec-1 decimals (min 1)
  float   disp_live;  // 2 decimals
  float   disp_wf;    // 2 decimals
};

struct TrPt { double t, thg, thp, thm; float w, ap, am; uint8_t moving; };

struct TrHyst {
  bool valid; float shown; int dec;
  void reset() { valid = false; shown = 0; dec = 0; }
  float update(float v, int d) {
    if (TR_ISNAN(v)) { valid = false; return NAN; }
    float lsb = powf(10.0f, -d);
    if (!valid || TR_ISNAN(shown) || d != dec || fabsf(v - shown) > 0.6f * lsb) {
      shown = roundf(v / lsb) * lsb; dec = d; valid = true;
    }
    return shown;
  }
};

class RpmTracker {
public:
  TrResult res;

  RpmTracker() { reset(); }

  // ---- Calibration memory (firmware keeps this in flash) ----
  // nv: gyro noise floor (dps^2, 0.5 Hz..Nyquist), ratio: full/high band noise, k: gyro scale, off: gyro offset (dps)
  struct Cal { float nv, ratio, k, off, offX, offY; };

  void setStoredCal(const Cal& c) {
    if (c.nv > 0 && c.ratio > 1.0f && c.ratio < 5.0f && noiseSrc < TR_NF_MEASURED) {
      noiseVar = c.nv; nfRatio = c.ratio; noiseSrc = TR_NF_STORED;
    }
    if (c.k > 0.9f && c.k < 1.1f) { k = c.k; kKnown = true; }
    if (fabsf(c.off) < TR_STILL_DPS && offM == 0) { off = c.off; offX = c.offX; offY = c.offY; }
    saved = c; haveSaved = true;
  }
  // true when something worth saving has changed (noise floor >25%, gyro scale >0.05%)
  bool calToSave(Cal& c) {
    Cal now = saved;
    bool changed = false;
    if (noiseSrc == TR_NF_MEASURED && nvCount >= 5) {
      if (!haveSaved || saved.nv <= 0 || fabs(noiseVar / saved.nv - 1.0) > 0.25) changed = true;
      now.nv = (float)noiseVar; now.ratio = (float)nfRatio; now.off = (float)off; now.offX = (float)offX; now.offY = (float)offY;
    }
    if (kFromLongWindow) {
      if (!haveSaved || fabs(kLong / saved.k - 1.0) > 0.0005) changed = true;
      now.k = (float)kLong;
    }
    if (!haveSaved && !(noiseSrc == TR_NF_MEASURED && nvCount >= 5) && !kFromLongWindow) return false;
    if (!haveSaved) { if (!kFromLongWindow) now.k = 0.0f; if (now.ratio <= 1.0f) now.ratio = TR_NF_RATIO; }   // k = 0: not measured yet
    if (!changed) return false;
    c = now; return true;
  }
  void calSaved(const Cal& c) { saved = c; haveSaved = true; }
  bool isStill() const { return offM >= 10; }               // still for 10 s: safe moment to write flash

  void reset() {
    havePrev = false; t = 0; theta = 0; off = 0; dtAvg = 1.0 / 208.0;
    blkInit = false; blkS = blkSS = blkY2 = blkH2 = blkA = blkSX = blkSY = 0; blkN = 0; offM = 0; offX = offY = 0; ux = uy = 0; gAvg = 1.0;
    haveMean = false; mx = my = 0; revSX = revSY = 0; revN = 0; revCount = 0; revTheta0 = 0; tWarm = 0;
    for (int s = 0; s < 2; s++) { for (int i = 0; i < 4; i++) lp[s][i] = 0; psi[s] = 0; angPrevValid[s] = false; angPrev[s] = 0; }
    decInit = false; decW = 0; decN = 0;
    head = 0; count = 0; spinning = false; lastW = 0; uHead = 0; uCount = 0; tMoving = -1e9; k = 1.0; nextReport = 0; reportNo = 0;
    hpX1 = hpX2 = hpY1 = hpY2 = 0; designHP();
    noiseVar = 0; noiseSrc = TR_NF_NONE; nvHead = 0; nvCount = 0; nfRatio = TR_NF_RATIO; kKnown = false; kFromLongWindow = false; kLong = 1.0; haveSaved = false; saved = Cal{0, 0, 0, 0, 0, 0}; hcX1 = hcX2 = hcY1 = hcY2 = 0; wfHead = 0; wfCount = 0;
    dispDec = 0; hRpm.reset(); hDev.reset(); hLive.reset(); hWf.reset();
    res = TrResult{0, TR_STOPPED, 0, NAN, NAN, 0, 0, 1, NAN, TR_NF_NONE, false, false, 0, 0, NAN, NAN, NAN, NAN};
  }

  // Feed one sample. Returns true when a new result (every 0.5 s) is in res.
  bool feed(uint32_t t_us, int16_t gxRaw, int16_t gyRaw, int16_t gzRaw, int16_t axRaw, int16_t ayRaw, int16_t azRaw) {
    double dt = 0;
    if (havePrev) dt = (double)(uint32_t)(t_us - prevUs) * 1e-6;
    prevUs = t_us; havePrev = true;
    if (dt > 0.5) dt = 0;                                  // longer gap: don't integrate
    t += dt;
    if (dt > 0) dtAvg += (dt - dtAvg) * 0.001;

    double gx = gxRaw * TR_GYRO_DPS, gy = gyRaw * TR_GYRO_DPS, gz = gzRaw * TR_GYRO_DPS;
    double ax = axRaw * TR_ACC_G, ay = ayRaw * TR_ACC_G, az = azRaw * TR_ACC_G;
    // rotation rate from all three axes: independent of how the device is tilted on the platter
    double cx = gx - offX, cy = gy - offY, cz = gz - off;
    double mag = sqrt(cx * cx + cy * cy + cz * cz);
    double x = (mag > TR_SPIN_DPS) ? (cz >= 0 ? mag : -mag) : cz;   // 3-axis rate while spinning, z axis while still
    // spin axis in the sensor frame, pointing "up" (same side as gravity reading)
    if (mag > TR_SPIN_DPS) {
      double sgn = (cz * az >= 0) ? 1.0 : -1.0;
      double a2 = dt > 0 ? dt / 0.2 : 0;
      ux += a2 * (sgn * cx / mag - ux); uy += a2 * (sgn * cy / mag - uy);
    }
    gAvg += (dt > 0 ? dt / 5.0 : 0) * (sqrt(ax * ax + ay * ay + az * az) - gAvg);

    // wow & flutter band filter (2nd-order Butterworth high-pass at 0.5 Hz)
    double y = hb0 * x + hb1 * hpX1 + hb2 * hpX2 - ha1 * hpY1 - ha2 * hpY2;
    hpX2 = hpX1; hpX1 = x; hpY2 = hpY1; hpY1 = y;
    double yh = hcb0 * x + hcb1 * hcX1 + hcb2 * hcX2 - hca1 * hcY1 - hca2 * hcY2;   // 20 Hz high band
    hcX2 = hcX1; hcX1 = x; hcY2 = hcY1; hcY1 = yh;

    // 1 s blocks: gyro offset + noise floor while still, W&F energy while spinning
    if (!blkInit) { blkT0 = t; blkInit = true; }
    blkS += gz; blkSS += gz * gz; blkSX += gx; blkSY += gy; blkN++; blkY2 += y * y; blkH2 += yh * yh; blkA += fabs(x);
    if (t - blkT0 >= 1.0) {
      double m = blkS / blkN;
      double v = blkSS / blkN - m * m;
      double sd = sqrt(v > 0 ? v : 0);
      if (fabs(m) < TR_STILL_DPS && sd < 0.3) {
        if (offM < 10) offM++;
        off += (m - off) / offM;
        offX += (blkSX / blkN - offX) / offM; offY += (blkSY / blkN - offY) / offM;
        if (offM >= 3) {                                   // filter has settled on a still platter
          nvBuf[nvHead] = blkY2 / blkN;                    // median of last 5 still seconds
          hvBuf[nvHead] = blkH2 / blkN;
          nvHead = (nvHead + 1) % 5; if (nvCount < 5) nvCount++;
          double mf = median5(nvBuf, nvCount), mh = median5(hvBuf, nvCount);
          noiseVar = mf;
          if (nvCount >= 5 && mh > 0) nfRatio = mf / mh;
          noiseSrc = TR_NF_MEASURED;
        }
        wfCount = 0;
      } else {
        offM = 0;
        if (fabs(m) > TR_SPIN_DPS) {
          wfY2[wfHead] = blkY2 / blkN; wfH2[wfHead] = blkH2 / blkN; wfA[wfHead] = blkA / blkN;
          wfHead = (wfHead + 1) % TR_WF_BLOCKS;
          if (wfCount < TR_WF_BLOCKS) wfCount++;
        } else wfCount = 0;
      }
      blkT0 = t; blkS = blkSS = blkY2 = blkH2 = blkA = blkSX = blkSY = 0; blkN = 0;
    }

    double w = x * TR_D2R;
    theta += w * dt;

    // accel mean removal: exact average over each full revolution while spinning
    // (the rotating gravity part cancels), simple 1 s average while not spinning
    if (!haveMean) { mx = ax; my = ay; haveMean = true; }
    double px = gAvg * ux, py = gAvg * uy;                 // gravity's fixed part predicted from the tilt
    if (spinning) {
      revSX += ax - px; revSY += ay - py; revN++;
      if (fabs(theta - revTheta0) >= TR_TWO_PI) {
        double rmx = revSX / revN, rmy = revSY / revN;
        if (revCount == 0) { mx = rmx; my = rmy; } else { mx += 0.5 * (rmx - mx); my += 0.5 * (rmy - my); }
        if (revCount < 1000) revCount++;
        if (revCount == 2) tWarm = t;
        revTheta0 += (theta > revTheta0 ? TR_TWO_PI : -TR_TWO_PI);
        revSX = revSY = 0; revN = 0;
      }
    } else {
      if (dt > 0) { double a = dt / 1.0; mx += a * (ax - mx); my += a * (ay - my); }
      revCount = 0; revSX = revSY = 0; revN = 0; revTheta0 = theta;
    }
    double zx = ax - (spinning ? mx + px : mx), zy = ay - (spinning ? my + py : my);

    // demodulate with the gyro angle (both handedness options)
    double th = fmod(theta, TR_TWO_PI);
    double c = cos(th), s = sin(th);
    double d[2][2] = { { zx * c - zy * s, zx * s + zy * c },
                       { zx * c + zy * s, zy * c - zx * s } };
    if (dt > 0) {
      double a = dt / TR_TAU_LP;
      for (int q = 0; q < 2; q++) {
        lp[q][0] += a * (d[q][0] - lp[q][0]); lp[q][1] += a * (d[q][1] - lp[q][1]);
        lp[q][2] += a * (lp[q][0] - lp[q][2]); lp[q][3] += a * (lp[q][1] - lp[q][3]);
      }
    }

    // decimate
    if (!decInit) { decT0 = t; decInit = true; }
    decW += w; decN++;
    if (t - decT0 >= TR_DEC) {
      decimated();
      designHP();                                          // follow the real sample rate
      decT0 = t; decW = 0; decN = 0;
    }
    if (t >= nextReport) {
      nextReport = t + 0.5;
      report();
      return true;
    }
    return false;
  }

private:
  bool havePrev; uint32_t prevUs; double t, theta, off, dtAvg;
  bool blkInit; double blkT0, blkS, blkSS, blkY2, blkH2, blkA, blkSX, blkSY; uint32_t blkN; int offM; double offX, offY, ux, uy, gAvg;
  bool haveMean; double mx, my, revSX, revSY, revTheta0, tWarm; uint32_t revN; int revCount;
  double lp[2][4], psi[2], angPrev[2]; bool angPrevValid[2];
  bool decInit; double decT0, decW; uint32_t decN;
  TrPt buf[TR_BUF_N]; int head, count;
  bool spinning; double k, nextReport, lastW; uint32_t reportNo;
  double uHx[6], uHy[6], uHt[6], tMoving; int uHead, uCount;
  double hb0, hb1, hb2, ha1, ha2, hpX1, hpX2, hpY1, hpY2;
  double noiseVar; uint8_t noiseSrc; double nvBuf[5], hvBuf[5]; int nvHead, nvCount; double nfRatio;
  bool kKnown, kFromLongWindow, haveSaved; double kLong; Cal saved;
  double hcb0, hcb1, hcb2, hca1, hca2, hcX1, hcX2, hcY1, hcY2;
  double wfY2[TR_WF_BLOCKS], wfH2[TR_WF_BLOCKS], wfA[TR_WF_BLOCKS]; int wfHead, wfCount;
  int dispDec; TrHyst hRpm, hDev, hLive, hWf;

  TrPt& at(int i) { return buf[(head - count + i + TR_BUF_N) % TR_BUF_N]; }   // i = 0 oldest

  static void butterHP(double fc, double fs, double& b0, double& b1, double& b2, double& a1, double& a2) {
    double K = tan(0.5 * TR_TWO_PI * fc / fs);             // bilinear 2nd-order Butterworth high-pass
    double q = sqrt(2.0);
    double norm = 1.0 / (1.0 + q * K + K * K);
    b0 = norm; b1 = -2.0 * norm; b2 = norm;
    a1 = 2.0 * (K * K - 1.0) * norm;
    a2 = (1.0 - q * K + K * K) * norm;
  }
  void designHP() {
    double fs = 1.0 / dtAvg;
    butterHP(TR_WF_HP_HZ, fs, hb0, hb1, hb2, ha1, ha2);
    butterHP(TR_NF_HP_HZ, fs, hcb0, hcb1, hcb2, hca1, hca2);
  }
  static double median5(const double* v, int n) {
    double srt[5] = {0, 0, 0, 0, 0}; for (int i = 0; i < n; i++) srt[i] = v[i];
    for (int i = 1; i < n; i++) for (int j = i; j > 0 && srt[j] < srt[j - 1]; j--) { double tmp = srt[j]; srt[j] = srt[j - 1]; srt[j - 1] = tmp; }
    return srt[n / 2];
  }

  void decimated() {
    double wavg = decW / decN;
    if (fabs(wavg) <= TR_SPIN_DPS * TR_D2R) {
      count = 0; spinning = false; uCount = 0;
      angPrevValid[0] = angPrevValid[1] = false; psi[0] = psi[1] = 0;
      return;
    }
    spinning = true;
    lastW = wavg;
    if (revCount < 2 || t - tWarm < 4.0 * TR_TAU_LP) {   // filters still locking on
      angPrevValid[0] = angPrevValid[1] = false; psi[0] = psi[1] = 0;
      return;
    }
    double amp[2];
    for (int q = 0; q < 2; q++) {
      double re = lp[q][2], im = lp[q][3];
      double ang = atan2(im, re);
      if (angPrevValid[q]) {
        double dpa = ang - angPrev[q];
        dpa -= TR_TWO_PI * round(dpa / TR_TWO_PI);
        psi[q] += dpa;
      }
      angPrev[q] = ang; angPrevValid[q] = true;
      amp[q] = sqrt(re * re + im * im);
    }
    // tilt change over the last second: device moving / being handled?
    uHx[uHead] = ux; uHy[uHead] = uy; uHt[uHead] = t;
    int oldest = (uHead + 1) % 6;
    bool moving = false;
    if (uCount >= 5) {
      double du = sqrt((ux - uHx[oldest]) * (ux - uHx[oldest]) + (uy - uHy[oldest]) * (uy - uHy[oldest]));
      double dtu = t - uHt[oldest];
      if (dtu > 0) moving = (du / dtu) > TR_TILT_RATE * TR_D2R;
    } else moving = true;
    uHead = (uHead + 1) % 6; if (uCount < 6) uCount++;
    if (moving) tMoving = t;
    TrPt& p = buf[head];
    p.t = t; p.thg = theta; p.thp = theta - psi[0]; p.thm = theta + psi[1];
    p.w = (float)wavg; p.ap = (float)amp[0]; p.am = (float)amp[1]; p.moving = moving ? 1 : 0;
    head = (head + 1) % TR_BUF_N;
    if (count < TR_BUF_N) count++;
  }

  // gyro speed (rad/s, uncalibrated) averaged over exactly the last revolution
  double oneRevSpeed(int n) {
    TrPt& last = at(n - 1);
    for (int i = n - 2; i >= 0; i--) {
      double dth = fabs(last.thg - at(i).thg);
      if (dth >= TR_TWO_PI) {
        TrPt& a = at(i); TrPt& b = at(i + 1);
        double db = fabs(last.thg - b.thg);
        double f = (TR_TWO_PI - db) / (dth - db);          // interpolate the exact 360 deg point
        double t0 = b.t + f * (a.t - b.t);
        return TR_TWO_PI / (last.t - t0);
      }
    }
    return -1;                                             // less than one revolution yet
  }

  static float nearestNominal(float rpm) {
    const float noms[3] = {100.0f / 3.0f, 45.0f, 78.26f};
    float best = noms[0];
    for (int i = 1; i < 3; i++) if (fabsf(rpm - noms[i]) < fabsf(rpm - best)) best = noms[i];
    return best;
  }

  void report() {
    reportNo++;
    res.t = t; res.state = TR_STOPPED; res.rpm_live = 0; res.rpm = NAN; res.sigma = NAN;
    res.window = 0; res.amp_mg = 0; res.k = (float)k; res.wf_pct = NAN; res.noise_src = noiseSrc; res.k_known = kKnown; res.moving = spinning && (t - tMoving < 1.0);
    int n = count;
    if (spinning && n < 2 * TR_P1) {                       // turning, filters still locking on
      res.state = TR_SETTLING; res.k_known = kKnown;
      res.rpm_live = (float)(fabs(lastW) * k * 60.0 / TR_TWO_PI);
      updateDisplay(); return;
    }
    if (!spinning || n < 2 * TR_P1) { updateDisplay(); return; }

    double live = 0;
    for (int i = n - TR_P1; i < n; i++) live += at(i).w;
    live = fabs(live / TR_P1);
    double ref = live;
    if (n >= 10 * TR_P1) {
      ref = 0;
      for (int i = n - 10 * TR_P1; i < n; i++) ref += at(i).w;
      ref = fabs(ref / (10 * TR_P1));
    }
    double rev = oneRevSpeed(n);
    if (rev > 0) live = rev;
    res.state = TR_SETTLING;

    // settled window: 2 s averages within tol of the last 10 s
    const int W2 = 2 * TR_P1;
    int lastBad1 = -1, lastBad3 = -1;
    double run = 0;
    for (int i = 0; i < n; i++) {
      run += fabs(at(i).w);
      if (i >= W2) run -= fabs(at(i - W2).w);
      if (i >= W2 - 1) {
        int j = i - W2 + 1;
        double dev = fabs((run / W2) / ref - 1.0);
        if (dev > 0.001) lastBad1 = j;
        if (dev > 0.003) lastBad3 = j;
      }
      if (at(i).moving) { lastBad1 = i; lastBad3 = i; }
    }
    int s1 = lastBad1 >= 0 ? lastBad1 + W2 : 0; if (s1 > n - 1) s1 = n - 1;
    int s3 = lastBad3 >= 0 ? lastBad3 + W2 : 0; if (s3 > n - 1) s3 = n - 1;
    double tEnd = at(n - 1).t;
    int start = (tEnd - at(s1).t >= 10.0) ? s1 : s3;
    bool settledLong = (tEnd - at(start).t >= 30.0);
    while (start < n - 1 && tEnd - at(start).t > TR_MEAN_MAX) start++;   // NAB: last minute
    double T = tEnd - at(start).t;
    res.window = (float)T;

    int m = n - start;
    double ap = 0, am = 0;
    for (int i = start; i < n; i++) { ap += at(i).ap; am += at(i).am; }
    ap /= m; am /= m;
    bool useP = ap >= am;
    double amp = useP ? ap : am;
    res.amp_mg = (float)(amp * 1000.0);

    if (T >= 10.0 && amp > TR_MIN_AMP_G) {
      double mt = 0, mth = 0, mg = 0;
      for (int i = start; i < n; i++) { TrPt& p = at(i); mt += p.t; mth += useP ? p.thp : p.thm; mg += p.thg; }
      mt /= m; mth /= m; mg /= m;
      double stt = 0, sth = 0, sg = 0;
      for (int i = start; i < n; i++) {
        TrPt& p = at(i); double tt = p.t - mt;
        stt += tt * tt; sth += tt * ((useP ? p.thp : p.thm) - mth); sg += tt * (p.thg - mg);
      }
      double wTrue = sth / stt, wG = sg / stt;
      double rr = 0;
      for (int i = start; i < n; i++) {
        TrPt& p = at(i); double tt = p.t - mt;
        double r = ((useP ? p.thp : p.thm) - mth) - wTrue * tt; rr += r * r;
      }
      double sigR = sqrt(rr / m);
      double nEff = T / 3.0; if (nEff < 3) nEff = 3;
      double sigW = sigR * sqrt(12.0) / (T * sqrt(nEff));
      k = wTrue / wG; kKnown = true;
      if (T >= TR_MEAN_MAX - 1.0 && offM == 0 && noiseSrc == TR_NF_MEASURED) { kLong = k; kFromLongWindow = true; }
      res.rpm = (float)(fabs(wTrue) * 60.0 / TR_TWO_PI);
      res.sigma = (float)(sigW * 60.0 / TR_TWO_PI);
      res.state = settledLong ? TR_SETTLED : TR_MEASURING;

      // wow & flutter over the last 10 s (only once settled data exists)
      if (wfCount >= 5) {
        double e = 0, a = 0, h = 0;
        for (int i = 0; i < wfCount; i++) { e += wfY2[i]; a += wfA[i]; h += wfH2[i]; }
        e /= wfCount; a /= wfCount; h /= wfCount;
        double nf = noiseVar;
        if (noiseSrc == TR_NF_NONE || noiseSrc == TR_NF_ESTIMATED) {        // estimate from the quiet high band
          nf = h * nfRatio; noiseSrc = TR_NF_ESTIMATED; noiseVar = nf;
        }
        res.noise_src = noiseSrc;
        double sig2 = e - nf;
        if (sig2 < 0) sig2 = 0;
        res.wf_pct = (float)(0.9003 * sqrt(sig2) / a * 100.0);   // average value of a sine = 0.9 x rms
      }
    } else if (amp <= TR_MIN_AMP_G && T >= 10.0) {
      res.state = TR_LOW_TILT;
    }
    res.k = (float)k; res.k_known = kKnown;
    res.rpm_live = (float)(live * k * 60.0 / TR_TWO_PI);
    updateDisplay();
  }

  void updateDisplay() {
    if (reportNo % 2) return;                              // display changes once per second
    if (TR_ISNAN(res.rpm)) {
      dispDec = 0; hRpm.reset(); hDev.reset(); hWf.reset();
      res.disp_dec = 0; res.disp_rpm = NAN; res.disp_dev = NAN; res.disp_wf = NAN;
      res.disp_live = (res.state == TR_STOPPED) ? NAN : hLive.update(res.rpm_live, 2);
      res.nominal = (res.state == TR_STOPPED) ? 0 : nearestNominal(res.rpm_live);
      return;
    }
    // decimals from uncertainty, with hysteresis on the thresholds
    const float up[4]   = {0, 0, 0.020f, 0.0020f};         // sigma below up[d] -> allow d decimals
    const float down[4] = {0, 0, 0.035f, 0.0035f};         // sigma above down[d] -> drop below d
    if (dispDec < 1) dispDec = 1;
    while (dispDec < 3 && res.sigma < up[dispDec + 1]) dispDec++;
    while (dispDec > 1 && res.sigma > down[dispDec]) dispDec--;
    res.nominal  = nearestNominal(res.rpm);
    res.disp_dec = (int8_t)dispDec;
    res.disp_rpm = hRpm.update(res.rpm, dispDec);
    int dd = dispDec - 1; if (dd < 1) dd = 1;
    res.disp_dev = hDev.update((res.rpm / res.nominal - 1.0f) * 100.0f, dd);
    res.disp_live = hLive.update(res.rpm_live, 2);
    res.disp_wf = hWf.update(res.wf_pct, 2);
  }
};
// =================== END RPM TRACKER ===================