// rwan - turntable speed meter, firmware v5.2 (two-tab sketch: rwan.ino + rpm_tracker.h, no build step)
// v5.1: renamed to rwan, BLE name "rwan"
// v5: tilt-proof (3-axis rotation rate), detects the device moving on the platter,
//   calibration memory (no need to start with the platter stopped)
//   60 s mean speed (NAB), per-revolution live, wow & flutter, display formatting
// Board: Seeed XIAO nRF52840 Sense  (Boards: "Seeed nRF52 Boards", NOT mbed)
// Library: Seeed Arduino LSM6DS3
//
// The board now works out the RPM itself and sends results twice a second:
//   - BLE characteristic ...7502 : results (monitor.py)
//   - USB serial 115200          : results as text (when plugged in)
// The raw stream (...7501, capture.py) is still there for analysis.
// Blue LED: blinking = advertising, solid = connected. Red blinking = IMU error.

#include <bluefruit.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include "LSM6DS3.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
using namespace Adafruit_LittleFS_Namespace;

#include "rpm_tracker.h"   // the measurement algorithm (second tab)

#define REG_CTRL3_C   0x12
#define REG_STATUS    0x1E
#define REG_OUTX_L_G  0x22   // gyro X,Y,Z then accel X,Y,Z follow (12 bytes)

LSM6DS3 imu(I2C_MODE, 0x6A);
RpmTracker tracker;

// ---------- calibration memory in internal flash ----------
#define CAL_FILE    "/rpmcal.bin"
#define CAL_MAGIC   0x52504D43u     // "RPMC"
#define CAL_VERSION 2             // v2: 3-axis gyro scale + x/y offsets
#define CAL_ODR     208             // noise floor depends on the IMU rate
struct __attribute__((packed)) CalRec { uint32_t magic; uint16_t version; uint16_t odr; RpmTracker::Cal cal; uint32_t check; };
// (plain-type parameters: the Arduino IDE auto-generates prototypes above the struct definitions)
uint32_t calCheck(const void* data, size_t len) {
  const uint8_t* p = (const uint8_t*)data; uint32_t h = 2166136261u;
  for (size_t i = 0; i < len; i++) { h ^= p[i]; h *= 16777619u; }
  return h;
}
bool calLoaded = false;
uint32_t lastCalSaveMs = 0;
bool calSavedThisSession = false;

void loadCal() {
  File f(InternalFS);
  if (!f.open(CAL_FILE, FILE_O_READ)) return;
  CalRec r;
  int n = f.read(&r, sizeof(r));
  f.close();
  if (n == (int)sizeof(r) && r.magic == CAL_MAGIC && r.version == CAL_VERSION && r.odr == CAL_ODR && r.check == calCheck(&r, sizeof(r) - 4)) {
    tracker.setStoredCal(r.cal);
    calLoaded = true;
  }
}

void maybeSaveCal() {
  if (!tracker.isStill()) return;                                   // only write flash while still
  if (calSavedThisSession && millis() - lastCalSaveMs < 600000UL) return;   // at most every 10 min
  RpmTracker::Cal c;
  if (!tracker.calToSave(c)) return;
  CalRec r; r.magic = CAL_MAGIC; r.version = CAL_VERSION; r.odr = CAL_ODR; r.cal = c; r.check = calCheck(&r, sizeof(r) - 4);
  InternalFS.remove(CAL_FILE);
  File f(InternalFS);
  if (f.open(CAL_FILE, FILE_O_WRITE)) {
    f.write((const uint8_t*)&r, sizeof(r));
    f.close();
    tracker.calSaved(c);
    calSavedThisSession = true; lastCalSaveMs = millis();
    if (Serial) { Serial.print("[calibration saved: noise "); Serial.print(c.nv, 6);
                  Serial.print(", k "); Serial.print(c.k, 5); Serial.print(", offset "); Serial.print(c.off, 3); Serial.println("]"); }
  }
}

// Service a3c87500-8ed3-4bdf-8a39-a01bebede295 (little-endian byte order below)
const uint8_t SVC_UUID[16] = {0x95,0xE2,0xED,0xEB,0x1B,0xA0,0x39,0x8A,0xDF,0x4B,0xD3,0x8E,0x00,0x75,0xC8,0xA3};
const uint8_t RAW_UUID[16] = {0x95,0xE2,0xED,0xEB,0x1B,0xA0,0x39,0x8A,0xDF,0x4B,0xD3,0x8E,0x01,0x75,0xC8,0xA3};
const uint8_t RES_UUID[16] = {0x95,0xE2,0xED,0xEB,0x1B,0xA0,0x39,0x8A,0xDF,0x4B,0xD3,0x8E,0x02,0x75,0xC8,0xA3};
BLEService        svc(SVC_UUID);
BLECharacteristic rawChr(RAW_UUID);
BLECharacteristic resChr(RES_UUID);

// Raw packet: [uint32 first sample index][uint8 count] + count x [uint32 t_us][6 x int16 raw]
const int HDR_BYTES    = 5;
const int SAMPLE_BYTES = 16;
const int MAX_PER_PKT  = 10;
uint8_t  pkt[HDR_BYTES + MAX_PER_PKT * SAMPLE_BYTES];
int      nInPkt = 0;
int      perPkt = 1;
uint32_t sampleIndex = 0;
uint32_t pktFirstIndex = 0;
volatile uint16_t connHandle = BLE_CONN_HANDLE_INVALID;

// Result packet (40 bytes, little-endian)
struct __attribute__((packed)) ResPkt {
  uint8_t  state;      // 0 stopped, 1 settling, 2 measuring, 3 settled, 4 low tilt
  uint8_t  flags;      // bits0-1: noise floor source (0 none,1 estimated,2 stored,3 measured), bit2: live calibrated, bit3: device moving
  int8_t   disp_dec;   // decimals for displayed RPM (0 = nothing to show yet)
  uint8_t  reserved;
  uint16_t window_ds;  // mean-speed window, 0.1 s units
  uint16_t amp_cmg;    // tilt signal, 0.01 mg units
  float    rpm;        // mean speed, NaN until available
  float    sigma;
  float    rpm_live;   // one-revolution average
  float    wf;         // wow & flutter %, NaN until available
  float    disp_rpm;   // display values (once per second, hysteresis)
  float    disp_dev;
  float    disp_live;
  float    disp_wf;
};

// ---------- crystal-based microsecond clock ----------
void startCrystalClock() {
  sd_clock_hfclk_request();                 // keep the 32 MHz crystal running
  uint32_t running = 0;
  do { sd_clock_hfclk_is_running(&running); } while (!running);

  NRF_TIMER3->TASKS_STOP  = 1;
  NRF_TIMER3->MODE        = TIMER_MODE_MODE_Timer;
  NRF_TIMER3->BITMODE     = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER3->PRESCALER   = 4;              // 16 MHz / 2^4 = 1 MHz
  NRF_TIMER3->TASKS_CLEAR = 1;
  NRF_TIMER3->TASKS_START = 1;
}

static inline uint32_t nowUs() {
  NRF_TIMER3->TASKS_CAPTURE[0] = 1;
  return NRF_TIMER3->CC[0];
}

void errorBlink() {
  pinMode(LED_RED, OUTPUT);
  while (1) { digitalWrite(LED_RED, LOW); delay(200); digitalWrite(LED_RED, HIGH); delay(200); }
}

// ---------- BLE callbacks ----------
void onConnect(uint16_t h) {
  connHandle = h;
  BLEConnection* c = Bluefruit.Connection(h);
  c->requestPHY();
  c->requestDataLengthUpdate();
  c->requestMtuExchange(247);
  nInPkt = 0;
}

void onDisconnect(uint16_t h, uint8_t reason) {
  (void)h; (void)reason;
  connHandle = BLE_CONN_HANDLE_INVALID;
  nInPkt = 0;
}

void setup() {
  Serial.begin(115200);

  // IMU: gyro +/-500 dps, accel +/-2 g, both 208 Hz
  imu.settings.gyroEnabled     = 1;
  imu.settings.gyroRange       = 500;
  imu.settings.gyroSampleRate  = 208;
  imu.settings.accelEnabled    = 1;
  imu.settings.accelRange      = 2;
  imu.settings.accelSampleRate = 208;
  imu.settings.accelBandWidth  = 100;
  if (imu.begin() != 0) errorBlink();
  Wire.setClock(400000);
  imu.writeRegister(REG_CTRL3_C, 0x44);     // block data update + auto-increment

  // BLE
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("rwan");
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  Bluefruit.Periph.setConnInterval(6, 12);  // 7.5-15 ms

  svc.begin();
  rawChr.setProperties(CHR_PROPS_NOTIFY);
  rawChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  rawChr.setMaxLen(sizeof(pkt));
  rawChr.begin();

  resChr.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
  resChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  resChr.setFixedLen(sizeof(ResPkt));
  resChr.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(svc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  InternalFS.begin();
  loadCal();

  startCrystalClock();                      // must come after Bluefruit.begin()
}

void publishResult() {
  const TrResult& r = tracker.res;
  ResPkt p;
  p.state     = r.state;
  p.flags     = (r.noise_src & 3) | (r.k_known ? 4 : 0) | (r.moving ? 8 : 0);
  p.disp_dec  = r.disp_dec;
  p.reserved  = 0;
  p.window_ds = (uint16_t)fminf(r.window * 10.0f, 65535.0f);
  p.amp_cmg   = (uint16_t)fminf(r.amp_mg * 100.0f, 65535.0f);
  p.rpm       = r.rpm;
  p.sigma     = r.sigma;
  p.rpm_live  = r.rpm_live;
  p.wf        = r.wf_pct;
  p.disp_rpm  = r.disp_rpm;
  p.disp_dev  = r.disp_dev;
  p.disp_live = r.disp_live;
  p.disp_wf   = r.disp_wf;

  resChr.write(&p, sizeof(p));              // readable value
  if (connHandle != BLE_CONN_HANDLE_INVALID && resChr.notifyEnabled(connHandle))
    resChr.notify(connHandle, &p, sizeof(p));

  static uint32_t nPub = 0;
  if (Serial && (++nPub % 2 == 0)) {        // serial: once per second, like a display
    static const char* names[] = {"stopped", "settling", "measuring", "settled", "low tilt"};
    Serial.print(names[r.state]);
    if (r.moving) Serial.print(" [moving]");
    if (r.disp_dec > 0) {
      int dd = r.disp_dec - 1; if (dd < 1) dd = 1;
      Serial.print(" | ");       Serial.print(r.disp_rpm, r.disp_dec); Serial.print(" RPM  ");
      if (r.disp_dev >= 0) Serial.print("+");
      Serial.print(r.disp_dev, dd); Serial.print("%");
      Serial.print(" | live ");  Serial.print(r.disp_live, 2);
      if (!TR_ISNAN(r.disp_wf)) { Serial.print(" | W&F "); Serial.print(r.disp_wf, 2); Serial.print("%");
                                  if (r.noise_src == TR_NF_ESTIMATED) Serial.print(" (est.)"); }
      Serial.print("   (");      Serial.print(r.rpm, 4); Serial.print(" +-"); Serial.print(r.sigma, 4);
      Serial.print(", ");        Serial.print(r.window, 0); Serial.print(" s, ");
      Serial.print(r.amp_mg, 2); Serial.println(" mg)");
    } else if (r.state != TR_STOPPED) {
      Serial.print(" | live ");  if (!r.k_known) Serial.print("~"); Serial.println(r.disp_live, 2);
    } else Serial.println();
  }
}

void loop() {
  uint8_t st = 0;
  imu.readRegister(&st, REG_STATUS);
  if (!(st & 0x02)) return;                 // no new gyro sample yet

  uint32_t t = nowUs();
  uint8_t raw[12];
  imu.readRegisterRegion(raw, REG_OUTX_L_G, 12);
  uint32_t idx = sampleIndex++;

  // --- on-board RPM tracking ---
  int16_t gx = (int16_t)(raw[0] | (raw[1] << 8));
  int16_t gy = (int16_t)(raw[2] | (raw[3] << 8));
  int16_t gz = (int16_t)(raw[4] | (raw[5] << 8));
  int16_t ax = (int16_t)(raw[6] | (raw[7] << 8));
  int16_t ay = (int16_t)(raw[8] | (raw[9] << 8));
  int16_t az = (int16_t)(raw[10] | (raw[11] << 8));
  if (tracker.feed(t, gx, gy, gz, ax, ay, az)) { publishResult(); maybeSaveCal(); }

  // --- optional raw stream (only if someone subscribed) ---
  bool streaming = (connHandle != BLE_CONN_HANDLE_INVALID) && rawChr.notifyEnabled(connHandle);
  if (!streaming) { nInPkt = 0; return; }

  if (nInPkt == 0) {
    BLEConnection* c = Bluefruit.Connection(connHandle);
    uint16_t mtu = c ? c->getMtu() : 23;
    perPkt = (mtu - 3 - HDR_BYTES) / SAMPLE_BYTES;
    if (perPkt < 1) perPkt = 1;
    if (perPkt > MAX_PER_PKT) perPkt = MAX_PER_PKT;
    pktFirstIndex = idx;
  }

  uint8_t* p = pkt + HDR_BYTES + nInPkt * SAMPLE_BYTES;
  memcpy(p, &t, 4);
  memcpy(p + 4, raw, 12);

  if (++nInPkt >= perPkt) {
    memcpy(pkt, &pktFirstIndex, 4);
    pkt[4] = (uint8_t)nInPkt;
    rawChr.notify(connHandle, pkt, HDR_BYTES + nInPkt * SAMPLE_BYTES);
    nInPkt = 0;
  }
}
