/*
 * MAX30101 pulse oximeter - STAGE 6 of 6: adaptive LED gain control (AGC)  
 * ----------------------------------------------------------------------------
 * Board  : Arduino Due (3.3 V logic)       Sensor: MAX30101 breakout, I2C 0x57
 * Wiring : 5V -> 5V   3V3 -> 3V3   GND -> GND   SDA -> SDA1   SCL -> SCL1  
 *
 * SERIAL OUTPUT (115200 baud)
 *   text (default, 1 Hz): t | HR | SpO2 | R | PI | LED red/IR | DC red/IR | AGC | status
 *   csv  (1 Hz): time_s,hr_bpm,spo2_pct,ratio_R,pi_pct,led_red_mA,led_ir_mA,dc_red,dc_ir,agc,status
 *   plot (100 Hz): IR_pulse, Red_pulse, Threshold, Beat
 *   log  (100 Hz): sample,red_raw,ir_raw,red_pulse,ir_pulse,threshold,beat_idx,hr_bpm,
 *                  led_red_mA,led_ir_mA
 *   Every LED current change is announced as a "# t=... LED current ..." line with its reason.
 *
 * COMMANDS TODO0
 *   a  AGC on / off              m  next output mode (text, csv, plot, log)
 *   R r I i + -  LED current +-1 mA (only with AGC off)
 *   d  sensor diagnostics        ?  help
 *
 * ----------------------------------------------------------------------------
 * EDUCATIONAL USE ONLY - not a medical device.
 */
#include <Wire.h>

/* ==========================================================================
 *  1. CONFIGURATION
 * ========================================================================== */

// ---- Serial / I2C ----
static const uint32_t SERIAL_BAUD = 115200;
static const uint8_t  MAX_ADDR    = 0x57;
static const uint32_t I2C_CLOCK   = 400000;
static const uint32_t POLL_MS     = 5;          // FIFO polling interval

// ---- Sensor setup (MAX30101 datasheet, SpO2 configuration register 0x0A) ----
static const uint8_t  CFG_SMP_AVE = 0x02;       // 0b010 = average 4 samples in FIFO
static const uint8_t  CFG_ADC_RGE = 0x01;       // 0b01  = 4096 nA full scale
static const uint8_t  CFG_SR      = 0x03;       // 0b011 = 400 samples/s (internal)
static const uint8_t  CFG_PW      = 0x03;       // 0b11  = 411 us pulse, 18-bit ADC
static const float    FS_HZ          = 100.0f;     // output rate = 400 / 4  (keep in sync!)
static const uint32_t ADC_FULL     = 262143;     // 2^18 - 1
static const float    LED_STEP_MA = 0.2f;       // LED_PA register LSB

// ---- LED current (register value, 0.2 mA per LSB) ----
static const uint8_t  LED_MIN     = 0x02;       // 0.4 mA
static const uint8_t  LED_MAX     = 0xFF;       // 51 mA
static const uint8_t  LED_DEFAULT = 0x20;       // 6.4 mA at power-up

// ---- Filtering ----
static const float    FC_HP = 0.6f;             // 2nd-order high-pass (2 x 1st-order), also the DC tracker [Hz]
static const float    FC_LP = 6.0f;             // two cascaded 1st-order low-passes [Hz]

// ---- Finger detection: optical coupling expressed in ADC counts per mA of IR current ----
static const float    FINGER_ON_CPM  = 4000.0f; // above -> finger present
static const float    FINGER_OFF_CPM = 1500.0f; // below -> finger removed (hysteresis)
static const uint16_t FINGER_ON_SAMPLES  = 30;  // must hold for 0.3 s
static const uint16_t FINGER_OFF_SAMPLES = 50;  // must hold for 0.5 s
static const uint16_t SETTLE_SAMPLES  = 150;    // data discarded after any LED change (1.5 s)
static const uint32_t ADC_SAT_LEVEL   = 250000; // raw sample >= this: ADC is clipping, result invalid
static const uint16_t SAT_HOLD_SAMPLES = 100;   // "SATURATED" is reported for 1 s after the last clipped sample

// ---- Beat detection ----
static const float    MIN_PULSE_FRAC = 0.0005f; // smallest accepted pulse peak: 0.05 % of DC
static const float    ENV_DECAY   = 0.995f;     // peak-envelope decay per sample (tau ~ 2 s)
static const float    IBI_MIN_MS  = 300.0f;     // 200 bpm
static const float    IBI_MAX_MS  = 2000.0f;    // 30 bpm
static const uint32_t MIN_IBI_SAMPLES = 30;     // refractory period (= IBI_MIN_MS at 100 Hz)
static const uint8_t  IBI_N       = 5;          // inter-beat intervals kept for the median
static const uint32_t HR_TIMEOUT  = 400;        // HR invalid if no beat for 4 s

// ---- SpO2 ----
static const uint16_t BLOCK_SAMPLES = 100;      // 1 s blocks
static const uint8_t  N_BLOCKS      = 4;        // R is computed over the last 4 s
static const float    SPO2_A = 0.0f;            // SpO2 = A*R^2 + B*R + C
static const float    SPO2_B = -25.0f;          // textbook line: 110 - 25*R
static const float    SPO2_C = 110.0f;
static const float    RATIO_MIN = 0.2f, RATIO_MAX = 3.0f;      // plausible ratio-of-ratios
static const float    MIN_PI_PCT = 0.1f;        // minimum perfusion index for a valid result

// ---- Adaptive gain control (LED current) ---- TODO1
// The AGC keeps the slowly varying (DC) part of each channel near the middle
// of the ADC range. Dead band = no change
static const uint8_t  LED_PROBE = 0x20;         // 6.4 mA, used while no finger is on the sensor
static const float    AGC_TARGET = 0.50f * ADC_FULL;   // aim for 50 % of full scale
static const float    AGC_LOW    = 0.30f * ADC_FULL;   // below -> increase current
static const float    AGC_HIGH   = 0.70f * ADC_FULL;   // above -> decrease current
static const uint16_t AGC_HOLDOFF     = 50;     // samples after a change before next regular step
static const uint16_t AGC_PERIOD      = 25;     // regular AGC evaluation every N samples
static const uint16_t AGC_SAT_HOLDOFF = 15;     // samples after a change before saturation check

/* ==========================================================================
 *  2. TYPES AND GLOBAL STATE
 * ========================================================================== */
enum OutMode { OUT_TEXT = 0, OUT_CSV = 1, OUT_PLOT = 2, OUT_LOG = 3 };
enum State   { ST_NO_FINGER = 0, ST_TRACKING = 1 };

struct Chan  { bool init; float dc, dc2, lp1, lp2, hp, ac; }; // filter state of one LED channel
struct Block { float acR2, acIR2, dcR, dcIR; };            // sums over BLOCK_SAMPLES samples

static OutMode  outMode    = OUT_TEXT;
static State    state      = ST_NO_FINGER;
static bool     agcEnabled = true;

static uint32_t sampleIdx = 0;                  // time base: one count = 1/FS_HZ seconds
static uint32_t rawRed = 0, rawIR = 0;          // latest raw ADC values (18 bit)
static uint32_t lastChangeIdx = 0;              // sample index of the last LED current change
static uint8_t  ledRed = LED_DEFAULT, ledIR = LED_DEFAULT;   // LED current register values
static uint8_t  i2cFails = 0;
static uint16_t fifoOverflows = 0;
static uint8_t  ovfStreak = 0;                  // consecutive polls with OVF_COUNTER != 0
static bool     ignoreOvf = false;              // set if OVF_COUNTER looks stuck on this board
static uint16_t settle = 0, fingerCnt = 0, lostCnt = 0, satHold = 0;

static float aHp, aLp;                          // IIR coefficients (computed in setup)
static Chan  cRed, cIR;

// beat detector
static float    pkEnv = 0, pkThr = 0, pkMax = 0;
static bool     pkIn = false, havePeak = false;
static uint32_t pkMaxIdx = 0, lastPeakIdx = 0, lastBeatIdx = 0, beatIdxOut = 0;
static float    ibiMs[IBI_N];
static uint8_t  ibiCount = 0, ibiHead = 0;

// SpO2 blocks
static Block    blocks[N_BLOCKS], acc;
static uint16_t accN = 0;
static uint8_t  blkHead = 0, blkValid = 0;

// results
static bool  spo2Valid = false, weakSignal = false;
static float spo2 = 0, ratioR = 0, perfIdx = 0;

// values for the plotter / log output
static float plotIR = 0, plotRed = 0, plotThr = 0, plotBeat = 0;

/* ==========================================================================
 *  3. MAX30101 REGISTER MAP AND DRIVER   (identical in all stages)
 * ========================================================================== */
static const uint8_t MXREG_FIFO_WR_PTR = 0x04;
static const uint8_t MXREG_FIFO_OVF    = 0x05;
static const uint8_t MXREG_FIFO_RD_PTR = 0x06;
static const uint8_t MXREG_FIFO_DATA   = 0x07;
static const uint8_t MXREG_FIFO_CFG    = 0x08;
static const uint8_t MXREG_MODE_CFG    = 0x09;
static const uint8_t MXREG_SPO2_CFG    = 0x0A;
static const uint8_t MXREG_LED1_PA     = 0x0C;    // RED
static const uint8_t MXREG_LED2_PA     = 0x0D;    // IR
static const uint8_t MXREG_LED3_PA     = 0x0E;    // GREEN (unused in SpO2 mode)
static const uint8_t MXREG_PILOT_PA    = 0x10;
static const uint8_t MXREG_PART_ID     = 0xFF;

static void note(const char *msg);               // status line starting with '#' (defined below)
static void restartProcessing();                 // restart the processing chain (defined below)

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MAX_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

static bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire1.beginTransmission(MAX_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission() != 0) return false;
  if (Wire1.requestFrom((uint8_t)MAX_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire1.read();
  return true;
}

static void flushFifo() {
  writeReg(MXREG_FIFO_WR_PTR, 0);
  writeReg(MXREG_FIFO_OVF, 0);
  writeReg(MXREG_FIFO_RD_PTR, 0);
}

static bool sensorInit() {
  uint8_t id = 0;
  if (!readRegs(MXREG_PART_ID, &id, 1)) return false;           // no ACK -> wiring problem
  if (id != 0x15) note("warning: unexpected PART_ID (expected 0x15)");

  writeReg(MXREG_MODE_CFG, 0x40);                                // soft reset
  uint8_t m = 0x40;
  uint32_t t0 = millis();
  while ((m & 0x40) && (millis() - t0) < 100) {                // RESET bit self-clears
    delay(2);
    readRegs(MXREG_MODE_CFG, &m, 1);
  }

  bool ok = true;
  ok &= writeReg(MXREG_FIFO_CFG, (uint8_t)((CFG_SMP_AVE << 5) | (1 << 4) | 0x0F)); // avg, rollover on
  ok &= writeReg(MXREG_SPO2_CFG, (uint8_t)((CFG_ADC_RGE << 5) | (CFG_SR << 2) | CFG_PW));
  ok &= writeReg(MXREG_LED1_PA, ledRed);
  ok &= writeReg(MXREG_LED2_PA, ledIR);
  ok &= writeReg(MXREG_LED3_PA, 0);
  ok &= writeReg(MXREG_PILOT_PA, 0);
  ok &= writeReg(MXREG_MODE_CFG, 0x03);                          // SpO2 mode: red + IR
  flushFifo();
  return ok;
}

static void printHex2(uint8_t v) {
  const char *hx = "0123456789ABCDEF";
  Serial.print("0x"); Serial.print(hx[v >> 4]); Serial.print(hx[v & 15]);
}

// Dump the FIFO pointers and the configuration registers (expected: MODE 0x03,
// FIFO_CFG 0x5F, SPO2_CFG 0x2F). Command 'd', and automatic on the first overflows.
static void printDiag(const char *why) {
  uint8_t wr = 0, ovf = 0, rd = 0, mode = 0, fcfg = 0, scfg = 0;
  readRegs(MXREG_FIFO_WR_PTR, &wr, 1);  readRegs(MXREG_FIFO_OVF, &ovf, 1);
  readRegs(MXREG_FIFO_RD_PTR, &rd, 1);  readRegs(MXREG_MODE_CFG, &mode, 1);
  readRegs(MXREG_FIFO_CFG, &fcfg, 1);   readRegs(MXREG_SPO2_CFG, &scfg, 1);
  Serial.print("# diag (");     Serial.print(why);
  Serial.print("): WR_PTR=");   Serial.print((int)wr);
  Serial.print(" OVF=");        Serial.print((int)ovf);
  Serial.print(" RD_PTR=");     Serial.print((int)rd);
  Serial.print(" MODE=");       printHex2(mode);
  Serial.print(" FIFO_CFG=");   printHex2(fcfg);
  Serial.print(" SPO2_CFG=");   printHex2(scfg);
  Serial.print(" overflows=");  Serial.println((int)fifoOverflows);
}

// Number of unread samples in the FIFO, or -1 on I2C error.
// Pointers are read one register at a time (like the SparkFun library does).
// OVF_COUNTER is only trusted while it behaves: it must go back to 0 after we
// flush; if it stays non-zero it is ignored and the pointer difference is used.
static int fifoAvailable() {
  uint8_t wr, ovf, rd;
  if (!readRegs(MXREG_FIFO_WR_PTR, &wr, 1)) return -1;
  if (!readRegs(MXREG_FIFO_OVF,    &ovf, 1)) return -1;
  if (!readRegs(MXREG_FIFO_RD_PTR, &rd, 1)) return -1;
  wr &= 0x1F; rd &= 0x1F; ovf &= 0x1F;

  if (ovf == 0) ovfStreak = 0;
  if (ovf != 0 && !ignoreOvf) {                                // real overrun: oldest samples are lost
    fifoOverflows++;
    if (fifoOverflows <= 3) printDiag("FIFO overflow");
    flushFifo();                                               // restart from an empty FIFO
    restartProcessing();
    if (++ovfStreak >= 3) {                                    // flush did not clear it -> not a real overflow
      ignoreOvf = true;
      note("OVF_COUNTER does not clear on this device - ignoring it, using pointer difference");
    } else {
      note("FIFO overflow - samples lost");
    }
    return 0;
  }
  return (wr - rd) & 0x1F;
}

static bool readSample(uint32_t &red, uint32_t &ir) {
  uint8_t b[6];
  if (!readRegs(MXREG_FIFO_DATA, b, 6)) return false;           // order: RED[3] then IR[3], MSB first
  red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
  ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
  return true;
}

static void i2cFailed() {
  if (++i2cFails == 1) note("I2C read error");
  if (i2cFails >= 50) {
    note("re-initialising sensor");
    i2cFails = 0;
    sensorInit();
    restartProcessing();
  }
}

/* ==========================================================================
 *  4. SIGNAL PROCESSING
 * ========================================================================== */

static void note(const char *msg) {             // status messages, '#' = comment line
  if (outMode == OUT_PLOT) return;
  Serial.print("# ");
  Serial.println(msg);
}

static float lpAlpha(float fc) {                // 1st-order IIR coefficient for corner fc
  float dt = 1.0f / FS_HZ;
  float rc = 1.0f / (2.0f * (float)PI * fc);
  return dt / (rc + dt);
}

static float ledMA(uint8_t v) { return v * LED_STEP_MA; }

static uint8_t clampLed(int v) {
  if (v < LED_MIN) v = LED_MIN;
  if (v > LED_MAX) v = LED_MAX;
  return (uint8_t)v;
}

// ---- per-channel filter: 2nd-order high-pass + 2nd-order low-pass => band-limited AC ----
// Both LED channels use identical filters, so their gains cancel in the ratio R.
static void chanUpdate(Chan &c, float x) {
  if (!c.init) { c.init = true; c.dc = x; c.dc2 = 0; c.lp1 = 0; c.lp2 = 0; c.hp = 0; }
  c.dc  += aHp * (x - c.dc);                    // slow baseline = DC level
  float h1 = x - c.dc;                          // high-pass stage 1: removes DC
  c.dc2 += aHp * (h1 - c.dc2);
  float h2 = h1 - c.dc2;                        // high-pass stage 2: suppresses respiration wander
  c.hp   = h2;
  c.lp1 += aLp * (h2 - c.lp1);                  // low-pass #1
  c.lp2 += aLp * (c.lp1 - c.lp2);               // low-pass #2
  c.ac   = c.lp2;                               // band-limited AC (systole = downward in reflectance)
}

// ---- beat detector ----
static void peakReset(bool clearIbi) {
  pkEnv = 0; pkThr = 0; pkIn = false; havePeak = false;
  if (clearIbi) { ibiCount = 0; ibiHead = 0; }
}

static void confirmBeat(uint32_t idx, float val) {
  plotBeat = val;
  beatIdxOut = idx;                              // for the log output
  if (havePeak) {
    float ms = (float)(idx - lastPeakIdx) * 1000.0f / FS_HZ;
    if (ms >= IBI_MIN_MS && ms <= IBI_MAX_MS) {
      ibiMs[ibiHead] = ms;
      ibiHead = (ibiHead + 1) % IBI_N;
      if (ibiCount < IBI_N) ibiCount++;
    }
  }
  lastPeakIdx = idx;
  lastBeatIdx = idx;
  havePeak = true;
}

// s = inverted, filtered IR AC signal (systole -> positive peak)
static void peakUpdate(float s, float dcIR) {
  float minThr = MIN_PULSE_FRAC * dcIR;
  pkThr = 0.5f * pkEnv;
  if (pkThr < minThr) pkThr = minThr;

  if (!pkIn) {
    // rising above threshold (and past refractory period) starts a candidate pulse
    if (s > pkThr && (!havePeak || (sampleIdx - lastPeakIdx) >= MIN_IBI_SAMPLES)) {
      pkIn = true; pkMax = s; pkMaxIdx = sampleIdx;
    }
  } else {
    if (s > pkMax) { pkMax = s; pkMaxIdx = sampleIdx; }
    if (s < pkThr) { pkIn = false; confirmBeat(pkMaxIdx, pkMax); }   // falling edge: maximum = beat
  }
  if (s > pkEnv) pkEnv = s; else pkEnv *= ENV_DECAY;                  // peak envelope
  plotThr = pkThr;
}

// Median of the stored intervals, then mean of those within +-20 % of it.
static bool heartRate(float &bpm) {
  if (state != ST_TRACKING || ibiCount < 3 || (sampleIdx - lastBeatIdx) > HR_TIMEOUT) return false;
  float t[IBI_N];
  for (uint8_t k = 0; k < ibiCount; k++) t[k] = ibiMs[k];
  for (uint8_t a = 1; a < ibiCount; a++) {                       // insertion sort
    float v = t[a]; int b = a - 1;
    while (b >= 0 && t[b] > v) { t[b + 1] = t[b]; b--; }
    t[b + 1] = v;
  }
  float med = (ibiCount & 1) ? t[ibiCount / 2] : 0.5f * (t[ibiCount / 2 - 1] + t[ibiCount / 2]);
  float sum = 0; uint8_t n = 0;
  for (uint8_t k = 0; k < ibiCount; k++)
    if (t[k] >= 0.8f * med && t[k] <= 1.2f * med) { sum += t[k]; n++; }
  bpm = 60000.0f / (sum / n);
  return true;
}

// ---- SpO2 from the ratio of ratios  R = (ACred/DCred) / (ACir/DCir) ----
static void computeSpO2() {
  float sR2 = 0, sI2 = 0, sDR = 0, sDI = 0;
  for (uint8_t b = 0; b < N_BLOCKS; b++) {
    sR2 += blocks[b].acR2;  sI2 += blocks[b].acIR2;
    sDR += blocks[b].dcR;   sDI += blocks[b].dcIR;
  }
  float n = (float)N_BLOCKS * BLOCK_SAMPLES;
  float acdcR = sqrtf(sR2 / n) / (sDR / n);       // RMS(AC) / mean(DC), red
  float acdcI = sqrtf(sI2 / n) / (sDI / n);       // RMS(AC) / mean(DC), IR

  perfIdx = 2.828f * acdcI * 100.0f;              // approx. peak-to-peak AC/DC in % (sine assumption)
  if (perfIdx < MIN_PI_PCT) { weakSignal = true; spo2Valid = false; return; }
  weakSignal = false;

  ratioR = acdcR / acdcI;
  if (ratioR < RATIO_MIN || ratioR > RATIO_MAX) { spo2Valid = false; return; }
  float s = SPO2_A * ratioR * ratioR + SPO2_B * ratioR + SPO2_C;
  if (s > 100.0f) s = 100.0f;
  if (s < 0.0f)   s = 0.0f;
  spo2 = s;
  spo2Valid = true;
}

static void accumulate() {
  acc.acR2  += cRed.ac * cRed.ac;
  acc.acIR2 += cIR.ac * cIR.ac;
  acc.dcR   += cRed.dc;
  acc.dcIR  += cIR.dc;
  if (++accN >= BLOCK_SAMPLES) {
    blocks[blkHead] = acc;
    blkHead = (blkHead + 1) % N_BLOCKS;
    if (blkValid < N_BLOCKS) blkValid++;
    memset(&acc, 0, sizeof(acc));
    accN = 0;
    if (blkValid >= N_BLOCKS) computeSpO2();
  }
}

static void resetBlocks() {
  memset(&acc, 0, sizeof(acc));
  accN = 0; blkHead = 0; blkValid = 0;
  spo2Valid = false; weakSignal = false;
}

/* ==========================================================================
 *  5. AUTOMATIC LED-CURRENT CONTROL
 * ========================================================================== */
// Everything that depends on a constant LED current (or on continuous data) must restart.
static void restartProcessing() {
  cRed.init = false; cIR.init = false;           // filters start again from the next sample
  peakReset(false);                              // keep the interval history, drop the beat timing
  resetBlocks();
  satHold = 0;
  settle = SETTLE_SAMPLES;                       // ... and discard the first 1.5 s
}

// Manual LED change. Everything that depends on a constant LED current restarts.
static void applyLeds(uint8_t r, uint8_t i, const char *why) {
  if (outMode != OUT_PLOT) {
    Serial.print("# t=");  Serial.print((unsigned long)(sampleIdx / (uint32_t)FS_HZ));
    Serial.print(" s  LED current: red "); Serial.print(ledMA(ledRed), 1);
    Serial.print(" -> ");  Serial.print(ledMA(r), 1);
    Serial.print(" mA, IR "); Serial.print(ledMA(ledIR), 1);
    Serial.print(" -> ");  Serial.print(ledMA(i), 1);
    Serial.print(" mA  (");  Serial.print(why);  Serial.println(")");
  }
  writeReg(MXREG_LED1_PA, r);
  writeReg(MXREG_LED2_PA, i);
  ledRed = r; ledIR = i;
  lastChangeIdx = sampleIdx;
  restartProcessing();
}

// Proportional step: new = old * target / measured DC, limited to x0.25 ... x4.
static uint8_t agcAdjust(uint8_t cur, float dc) {
  if (dc >= AGC_LOW && dc <= AGC_HIGH) return cur;               // inside dead band
  float ratio = AGC_TARGET / (dc > 1.0f ? dc : 1.0f);
  if (ratio > 4.0f)  ratio = 4.0f;
  if (ratio < 0.25f) ratio = 0.25f;
  return clampLed((int)lroundf(cur * ratio));
}

static void agcStep() {
  uint32_t since = sampleIdx - lastChangeIdx;
  uint8_t r = ledRed, i = ledIR;
  const char *why = 0;

  // fast path: a clipped sample means the DC estimate is meaningless -> halve at once
  if (since >= AGC_SAT_HOLDOFF) {
    if (rawRed >= ADC_SAT_LEVEL) { r = clampLed(ledRed / 2); why = "ADC saturation"; }
    if (rawIR  >= ADC_SAT_LEVEL) { i = clampLed(ledIR  / 2); why = "ADC saturation"; }
  }
  // regular path: bring DC back to the target if it left the dead band
  if (!why && since >= AGC_HOLDOFF && (sampleIdx % AGC_PERIOD) == 0) {
    uint8_t nr = agcAdjust(ledRed, cRed.dc);
    uint8_t ni = agcAdjust(ledIR,  cIR.dc);
    if (nr != r || ni != i) { r = nr; i = ni; why = "DC level out of range"; }
  }
  if (why && (r != ledRed || i != ledIR)) applyLeds(r, i, why);
}

/* ==========================================================================
 *  6. STATE MACHINE (one call per FIFO sample)
 * ========================================================================== */
static void startTracking() {
  state = ST_TRACKING;
  lostCnt = 0;
  peakReset(true);
  restartProcessing();
  lastChangeIdx = sampleIdx;
  note("finger detected");
}

static void stopTracking() {
  state = ST_NO_FINGER;
  fingerCnt = 0;
  peakReset(true);
  restartProcessing();
  settle = 0;
  plotIR = plotRed = plotThr = plotBeat = 0;
  if (agcEnabled) {                                              // back to low "probe" current
    ledRed = ledIR = LED_PROBE;
    writeReg(MXREG_LED1_PA, ledRed);
    writeReg(MXREG_LED2_PA, ledIR);
  }
  note("finger removed");
}

static void processSample(uint32_t red, uint32_t ir) {
  sampleIdx++;
  rawRed = red; rawIR = ir;
  plotBeat = 0; beatIdxOut = 0;
  float cpm = (float)ir / (ledMA(ledIR));                        // counts per mA = optical coupling

  if (state == ST_NO_FINGER) {
    if (cpm >= FINGER_ON_CPM) { if (++fingerCnt >= FINGER_ON_SAMPLES) startTracking(); }
    else fingerCnt = 0;
    return;
  }

  // ---- tracking ----
  chanUpdate(cRed, (float)red);
  chanUpdate(cIR,  (float)ir);
  plotIR  = -cIR.ac;                                             // inverted: systole = upward peak
  plotRed = -cRed.ac;

  if (cpm < FINGER_OFF_CPM) { if (++lostCnt >= FINGER_OFF_SAMPLES) { stopTracking(); return; } }
  else lostCnt = 0;

  if (agcEnabled) agcStep();
  if (settle > 0) { settle--; return; }                          // discard data right after a change

  if (red >= ADC_SAT_LEVEL || ir >= ADC_SAT_LEVEL) {             // clipped ADC: AC/DC would be meaningless
    satHold = SAT_HOLD_SAMPLES;                                  // (matters most with AGC off)
    resetBlocks();
    return;
  }
  if (satHold > 0) satHold--;

  peakUpdate(-cIR.ac, cIR.dc);
  accumulate();
}

/* ==========================================================================
 *  7. OUTPUT AND COMMANDS
 * ========================================================================== */
static const char *statusText() {
  if (state == ST_NO_FINGER)  return "NO_FINGER";
  if (settle > 0)             return "SETTLING";
  if (satHold > 0)            return "SATURATED";
  if (blkValid < N_BLOCKS)    return "ACQUIRING";
  if (weakSignal)             return "WEAK_SIGNAL";
  if (!spo2Valid)             return "POOR_SIGNAL";
  return "OK";
}

static void printOrDash(bool ok, float v, int dec, const char *dash) {
  if (ok) Serial.print(v, dec); else Serial.print(dash);
}

static void printText() {
  float bpm = 0; bool hrOk = heartRate(bpm);
  bool rOk = (state == ST_TRACKING && blkValid >= N_BLOCKS && !weakSignal);
  float dcR = cRed.init ? cRed.dc : (float)rawRed;
  float dcI = cIR.init  ? cIR.dc  : (float)rawIR;

  Serial.print("t=");        Serial.print((unsigned long)(sampleIdx / (uint32_t)FS_HZ));
  Serial.print(" s | HR ");  printOrDash(hrOk, bpm, 0, "--");
  Serial.print(" bpm | SpO2 "); printOrDash(spo2Valid, spo2, 1, "--");
  Serial.print(" % | R ");   printOrDash(rOk, ratioR, 2, "--");
  Serial.print(" | PI ");    printOrDash(rOk, perfIdx, 2, "--");
  Serial.print(" % | LED red "); Serial.print(ledMA(ledRed), 1);
  Serial.print(" / IR ");    Serial.print(ledMA(ledIR), 1);
  Serial.print(" mA | DC red "); Serial.print((long)dcR);
  Serial.print(" / IR ");    Serial.print((long)dcI);
  Serial.print(" | AGC ");   Serial.print(agcEnabled ? "on" : "off");
  Serial.print(" | ");       Serial.println(statusText());
}

static void printCsv() {
  float bpm = 0; bool hrOk = heartRate(bpm);
  bool rOk = (state == ST_TRACKING && blkValid >= N_BLOCKS && !weakSignal);
  float dcR = cRed.init ? cRed.dc : (float)rawRed;
  float dcI = cIR.init  ? cIR.dc  : (float)rawIR;

  Serial.print((unsigned long)(sampleIdx / (uint32_t)FS_HZ)); Serial.print(',');
  printOrDash(hrOk, bpm, 1, "NaN");          Serial.print(',');
  printOrDash(spo2Valid, spo2, 1, "NaN");    Serial.print(',');
  printOrDash(rOk, ratioR, 3, "NaN");        Serial.print(',');
  printOrDash(rOk, perfIdx, 2, "NaN");       Serial.print(',');
  Serial.print(ledMA(ledRed), 1);            Serial.print(',');
  Serial.print(ledMA(ledIR), 1);             Serial.print(',');
  Serial.print((long)dcR);                   Serial.print(',');
  Serial.print((long)dcI);                   Serial.print(',');
  Serial.print(agcEnabled ? 1 : 0);          Serial.print(',');
  Serial.println(statusText());
}

static void printPlot() {                       // label:value pairs for the Arduino IDE Serial Plotter
  Serial.print("IR_pulse:");  Serial.print(plotIR, 1);
  Serial.print(",Red_pulse:"); Serial.print(plotRed, 1);
  Serial.print(",Threshold:"); Serial.print(plotThr, 1);
  Serial.print(",Beat:");     Serial.println(plotBeat, 1);
}

static void printLog() {
  float bpm = 0; bool hrOk = heartRate(bpm);
  Serial.print((unsigned long)sampleIdx);    Serial.print(',');
  Serial.print((unsigned long)rawRed);       Serial.print(',');
  Serial.print((unsigned long)rawIR);        Serial.print(',');
  Serial.print(-cRed.ac, 1);                 Serial.print(',');
  Serial.print(plotIR, 1);                   Serial.print(',');
  Serial.print(plotThr, 1);                  Serial.print(',');
  Serial.print((unsigned long)beatIdxOut);   Serial.print(',');
  printOrDash(hrOk, bpm, 1, "NaN");          Serial.print(',');
  Serial.print(ledMA(ledRed), 1);            Serial.print(',');
  Serial.println(ledMA(ledIR), 1);
}

static void printCsvHeader() {
  Serial.println("time_s,hr_bpm,spo2_pct,ratio_R,pi_pct,led_red_mA,led_ir_mA,dc_red,dc_ir,agc,status");
}
static void printLogHeader() {
  Serial.println("sample,red_raw,ir_raw,red_pulse,ir_pulse,threshold,beat_idx,hr_bpm,led_red_mA,led_ir_mA");
}

static void outputSample() {
  if (outMode == OUT_PLOT) { printPlot(); return; }
  if (outMode == OUT_LOG)  { printLog();  return; }
  if ((sampleIdx % (uint32_t)FS_HZ) != 0) return;                // once per second
  if (outMode == OUT_TEXT) printText(); else printCsv();
}

static void printHelp() {
  Serial.println("# MAX30101 stage 6: complete pulse oximeter with AGC  (educational use only)");
  Serial.println("# commands: m = output mode (text/csv/plot/log), a = AGC on/off, R/r I/i +/- = LED current (AGC off),");
  Serial.println("#           d = sensor diagnostics, ? = help");
}

static void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'm') {
      outMode = (OutMode)((outMode + 1) % 4);
      if (outMode == OUT_CSV) printCsvHeader();
      if (outMode == OUT_LOG) printLogHeader();
      if (outMode == OUT_TEXT) note("output mode: text");
    } else if (c == 'a') {
      agcEnabled = !agcEnabled;
      note(agcEnabled ? "AGC on" : "AGC off - LED currents are now fixed");
      if (agcEnabled && state == ST_NO_FINGER) {
        ledRed = ledIR = LED_PROBE;
        writeReg(MXREG_LED1_PA, ledRed);
        writeReg(MXREG_LED2_PA, ledIR);
      }
    } else if (c == 'd') {
      printDiag("on request");
    } else if (c == '?') {
      printHelp();
    } else if (c == '+' || c == '-' || c == 'R' || c == 'r' || c == 'I' || c == 'i') {
      if (agcEnabled) { note("switch AGC off first (command 'a')"); continue; }
      int d = (c == '+' || c == 'R' || c == 'I') ? 5 : -5;           // 5 LSB = 1 mA
      uint8_t r = ledRed, i = ledIR;
      if (c != 'I' && c != 'i') r = clampLed(ledRed + d);             // + - R r change the red LED
      if (c != 'R' && c != 'r') i = clampLed(ledIR  + d);             // + - I i change the IR LED
      applyLeds(r, i, "manual");
    }
  }
}

/* ==========================================================================
 *  8. ARDUINO ENTRY POINTS
 * ========================================================================== */
void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire1.begin();                                  // Due: pins 20 (SDA) / 21 (SCL)
  Wire1.setClock(I2C_CLOCK);
  aHp = lpAlpha(FC_HP);
  aLp = lpAlpha(FC_LP);

  printHelp();
  while (!sensorInit()) {
    Serial.println("# MAX30101 not found - check wiring (3V3, GND, SDA=20, SCL=21)");
    delay(1000);
  }
  note("sensor initialised - place a fingertip on the sensor without pressing hard");
}

void loop() {
  handleSerial();

  static uint32_t lastPoll = 0;
  uint32_t now = millis();
  if ((now - lastPoll) < POLL_MS) return;
  lastPoll = now;

  int n = fifoAvailable();
  if (n < 0) { i2cFailed(); return; }
  i2cFails = 0;

  while (n-- > 0) {
    uint32_t r, i;
    if (!readSample(r, i)) { i2cFailed(); break; }
    processSample(r, i);
    outputSample();
  }
}
