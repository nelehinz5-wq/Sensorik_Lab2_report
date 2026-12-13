/*
 * MAX30101 pulse oximeter - STAGE 3 of 6: filtering of the raw values
 * ----------------------------------------------------------------------------
 * Board  : Arduino Due (3.3 V logic)       Sensor: MAX30101 breakout, I2C 0x57
 * Wiring : 5V -> 5V   3V3 -> 3V3   GND -> GND   SDA -> SDA1   SCL -> SCL1  
 *
 *
 * SERIAL OUTPUT (115200 baud) TODO0
 *   Plotter mode (default): IR_hp, IR_pulse, Red_pulse   (Arduino Serial Plotter)
 *   Log mode (m): CSV  sample,red_raw,ir_raw,ir_dc,ir_hp,red_pulse,ir_pulse,led_red_mA,led_ir_mA
 *
 * COMMANDS
 *   m  switch plotter / log      R r I i + -  LED current (as in stage 2)
 *   d  sensor diagnostics        ?  help
 *
 * TASKS FOR THE REPORT
 *   1. Log with a finger on the sensor.  Plot on a common time axis: IR raw, DC estimate,
 *      high-passed signal, band-passed pulse.  [figure 4]
 *   2. Vary FC_HP (0.3 / 0.6 / 1.0 Hz) and FC_LP (3 / 6 / 10 Hz). Describe the trade-off
 *      between noise suppression and waveform distortion.
 *   3. While plotting, change the LED current with + / -. Why does the filter output spike?
 *      (Stage 4 restarts the filters and discards data after every change.)
 *   4. Breathe deeply and slowly. Is the baseline wander visible in IR_hp?
 *   5. Compute the amplitude spectrum of the raw and the filtered signal (e.g. FFT in Python).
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

// ---- Filtering ---- TODO1
static const float    FC_HP = 0.6f;             // 2nd-order high-pass (2 x 1st-order), also the DC tracker [Hz]
static const float    FC_LP = 6.0f;             // two cascaded 1st-order low-passes [Hz]

/* ==========================================================================
 *  2. TYPES AND GLOBAL STATE
 * ========================================================================== */
enum OutMode { OUT_PLOT = 0, OUT_LOG = 1 };

struct Chan  { bool init; float dc, dc2, lp1, lp2, hp, ac; }; // filter state of one LED channel

static OutMode  outMode = OUT_PLOT;

static uint32_t sampleIdx = 0;                  // time base: one count = 1/FS_HZ seconds
static uint32_t rawRed = 0, rawIR = 0;          // latest raw ADC values (18 bit)
static uint8_t  ledRed = LED_DEFAULT, ledIR = LED_DEFAULT;   // LED current register values
static uint8_t  i2cFails = 0;
static uint16_t fifoOverflows = 0;
static uint8_t  ovfStreak = 0;                  // consecutive polls with OVF_COUNTER != 0
static bool     ignoreOvf = false;              // set if OVF_COUNTER looks stuck on this board

static float aHp, aLp;                          // IIR coefficients (computed in setup)
static Chan  cRed, cIR;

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
 *  4. FILTERING, LED CONTROL, OUTPUT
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

// A new filter start: the first sample initialises the DC tracker.
static void restartProcessing() {
  cRed.init = false;
  cIR.init  = false;
}

static void setLeds(uint8_t r, uint8_t i, bool announce) {
  if (announce && outMode != OUT_PLOT) {
    Serial.print("# LED current: red "); Serial.print(ledMA(ledRed), 1);
    Serial.print(" -> ");  Serial.print(ledMA(r), 1);
    Serial.print(" mA, IR "); Serial.print(ledMA(ledIR), 1);
    Serial.print(" -> ");  Serial.print(ledMA(i), 1);
    Serial.println(" mA");
  }
  writeReg(MXREG_LED1_PA, r);
  writeReg(MXREG_LED2_PA, i);
  ledRed = r; ledIR = i;                        // NOTE: the filters are NOT restarted here (see task 3)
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

static void processSample(uint32_t red, uint32_t ir) {
  sampleIdx++;
  rawRed = red;
  rawIR  = ir;
  chanUpdate(cRed, (float)red);
  chanUpdate(cIR,  (float)ir);
}

static void printLogHeader() {
  Serial.println("sample,red_raw,ir_raw,ir_dc,ir_hp,red_pulse,ir_pulse,led_red_mA,led_ir_mA");
}

static void outputSample() {
  if (outMode == OUT_PLOT) {                    // label:value pairs for the Arduino IDE Serial Plotter
    Serial.print("IR_hp:");      Serial.print(cIR.hp, 1);
    Serial.print(",IR_pulse:");  Serial.print(-cIR.ac, 1);
    Serial.print(",Red_pulse:"); Serial.println(-cRed.ac, 1);
    return;
  }
  Serial.print((unsigned long)sampleIdx); Serial.print(',');
  Serial.print((unsigned long)rawRed);    Serial.print(',');
  Serial.print((unsigned long)rawIR);     Serial.print(',');
  Serial.print((long)cIR.dc);             Serial.print(',');
  Serial.print(cIR.hp, 1);                Serial.print(',');
  Serial.print(-cRed.ac, 1);              Serial.print(',');
  Serial.print(-cIR.ac, 1);               Serial.print(',');
  Serial.print(ledMA(ledRed), 1);         Serial.print(',');
  Serial.println(ledMA(ledIR), 1);
}

static void printHelp() {
  Serial.println("# MAX30101 stage 3: filtering  (educational use only)");
  Serial.println("# commands: m = plotter/log, R/r I/i +/- = LED current, d = sensor diagnostics, ? = help");
}

static void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'm') {
      outMode = (OutMode)((outMode + 1) % 2);
      if (outMode == OUT_LOG) printLogHeader();
    } else if (c == 'd') {
      printDiag("on request");
    } else if (c == '?') {
      printHelp();
    } else if (c == '+' || c == '-' || c == 'R' || c == 'r' || c == 'I' || c == 'i') {
      int d = (c == '+' || c == 'R' || c == 'I') ? 5 : -5;           // 5 LSB = 1 mA
      uint8_t r = ledRed, i = ledIR;
      if (c != 'I' && c != 'i') r = clampLed(ledRed + d);             // + - R r change the red LED
      if (c != 'R' && c != 'r') i = clampLed(ledIR  + d);             // + - I i change the IR LED
      setLeds(r, i, true);
    }
  }
}

/* ==========================================================================
 *  5. ARDUINO ENTRY POINTS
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
