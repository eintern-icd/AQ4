// NORVI-X-AQ4 MASTER - ESP32-S3 (v3)
// CH1/CH2: 0-10 V; CH3/CH4: 4-20 mA
// ON/OFF per channel, default ON value per channel.
// Needs the new NORVI_X_AQ4_SLAVE.ino (regs 25..33, reg 24 high nibble).
// Fail-safe protocol: heartbeat reads slave registers 1..24 every 1 s.
// All channels start OFF at power-up; switch them ON from the screen.
// Shared I2C bus: no GPIO clock-pulsing recovery is performed. The I2C driver
// is restarted after 3 failed heartbeats in a row.


#include <Wire.h>
#include "RTClib.h"
#include <SPI.h>
#include "FS.h"
#include "SD.h"
#include "TFT_eSPI.h"
#include <CST816S.h>
#include "Free_Fonts.h"


#define SDA_PIN 8
#define SCL_PIN 9
#define MISO_PIN 13
#define MOSI_PIN 11
#define SCLK_PIN 12
#define PORT_RST 38
#define SD_chipSelect 42
#define DAC_ADDR 0x5F


#define HEARTBEAT_INTERVAL_MS 1000UL
#define HW_RECOVERY_RETRY_MS 10000UL   // retry interval after a latched hardware fault
#define I2C_TIMEOUT_MS 50
#define FAILSAFE_MODE_DEFAULT 0xA0  // CH1/2 zero DAC; CH3/4 HIGH-Z
#define RECOVERY_COMMAND 0xA5


CST816S touch(8, 9, 47, 48);
TFT_eSPI tft = TFT_eSPI();


struct Channel {
  const char* label;
  float value;
  float minV;
  float maxV;
  float step;
  const char* unit;
  uint8_t ioChannel;
};


Channel channels[4] = {
  {"CH1", 0.0, 0.0, 10.0, 0.5, "V", 1},
  {"CH2", 0.0, 0.0, 10.0, 0.5, "V", 2},
  {"CH3", 4.0, 4.0, 20.0, 0.5, "mA", 3},
  {"CH4", 4.0, 4.0, 20.0, 0.5, "mA", 4}
};


int activeCh = 0;
String lastStatus = "Starting...";
String commStatus = "AQ4: checking";
bool aq4Online = false;
bool failsafeReported = false;
uint32_t lastHeartbeatMs = 0;
uint32_t lastRecoveryMs = 0;
uint8_t i2cFailCount = 0;
uint8_t hbFailCount = 0;              // failed heartbeats in a row
uint8_t slaveSnapshot[24] = {0};
uint8_t chActiveMask = 0x00;          // bit n = CH(n+1) is outputting (normal operation)
uint16_t hwLatch = 0;                 // latched alert bits reported by the slave
uint16_t sentCode[4] = {0, 0, 0, 0};  // last DAC code actually written to the slave
bool chOn[4] = {false, false, false, false};      // ALL channels start OFF at power-up
float onValue[4] = {0.0f, 0.0f, 4.0f, 4.0f};      // value used when a channel is switched ON
uint8_t chEnabledMask = 0x00;                     // slave's enable state (reg 24 high nibble)
int16_t W, H;


struct Rect { int16_t x, y, w, h; };
Rect chBtn[4], btnMinus, btnPlus, btnSend, btnOnOff, btnSetDef;
int valueAreaTop, valueAreaH, statusAreaTop, statusAreaH;
unsigned long lastTouchMs = 0;
const unsigned long TOUCH_DEBOUNCE_MS = 220;


// The slave also limits current outputs to 4-20 mA; the master does the same
// so the screen never shows a value the module will not output.
static uint16_t codeFor(const Channel &c, float value) {
  const bool isCurrent = (c.ioChannel > 2);
  if (isCurrent) {
    if (value < 4.0f)  value = 4.0f;
    if (value > 20.0f) value = 20.0f;
  }
  const float fullScale = isCurrent ? 25.0f : 11.0f;
  float code = (value / fullScale) * 8191.0f;
  if (code < 0) code = 0;
  if (code > 8191) code = 8191;
  return (uint16_t)(code + 0.5f);
}


static uint16_t dacCodeFor(const Channel &c) { return codeFor(c, c.value); }


String describeHwLatch(uint16_t m) {
  String r;
  for (int i = 0; i < 4; i++)
    if (m & (1 << i)) { if (r.length()) r += ","; r += "CH" + String(i + 1); }
  static const struct { uint8_t bit; const char *name; } g[] = {
    {4, "TEMP"}, {5, "CHGPUMP"}, {6, "ALDO5V"}, {7, "AVDD"}, {8, "DVCC"},
    {9, "ALDO1V8"}, {12, "SPI-CLK"}, {13, "SPI-CRC"}, {14, "CAL-MEM"}, {15, "RESET"}
  };
  for (auto &x : g)
    if (m & (1 << x.bit)) { if (r.length()) r += ","; r += x.name; }
  return r;
}


bool writeRegisters(uint8_t startReg, const uint8_t *data, size_t len) {
  Wire.beginTransmission(DAC_ADDR);
  Wire.write(startReg);
  for (size_t i = 0; i < len; ++i) Wire.write(data[i]);
  uint8_t err = Wire.endTransmission(true);
  if (err != 0) {
    Serial.printf("AQ4 I2C write failed reg=%u err=%u\n", startReg, err);
    if (i2cFailCount < 255) ++i2cFailCount;
    return false;
  }
  i2cFailCount = 0;
  return true;
}


bool writeRegister(uint8_t reg, uint8_t value) {
  return writeRegisters(reg, &value, 1);
}


// The slave always returns registers from 1, so the pointer write is not
// needed (one bus transaction less).
bool readSlaveRegisters(uint8_t *dst, size_t len) {
  size_t received = Wire.requestFrom((uint8_t)DAC_ADDR, (uint8_t)len, (uint8_t)true);
  if (received != len) {
    while (Wire.available()) (void)Wire.read();
    Serial.printf("AQ4 short read: %u/%u\n", (unsigned)received, (unsigned)len);
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    if (!Wire.available()) return false;
    dst[i] = (uint8_t)Wire.read();
  }
  return true;
}


// ---------------- ON/OFF and default-value helpers ----------------
uint8_t enableMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < 4; ++i) if (chOn[i]) m |= (1 << i);
  return m;
}


bool writeEnableMask() { return writeRegister(25, enableMask()); }


// Default ON value of channel i -> slave regs 26 + 2*i
bool writeOnValue(uint8_t i) {
  uint16_t code = codeFor(channels[i], onValue[i]);
  uint8_t b[2] = {(uint8_t)(code >> 8), (uint8_t)code};
  return writeRegisters(26 + 2 * i, b, 2);
}


// Reads the slave and refreshes chActiveMask, chEnabledMask and hwLatch.
bool refreshChannelState(uint8_t *dOut = nullptr) {
  uint8_t d[24];
  if (!readSlaveRegisters(d, sizeof(d))) return false;
  chActiveMask  = d[23] & 0x0F;
  chEnabledMask = d[23] >> 4;
  hwLatch = (uint16_t)d[21] | ((uint16_t)d[22] << 8);
  if (dOut) memcpy(dOut, d, sizeof(d));
  return true;
}


// ---------------- Configuration and recovery ----------------
// Uses the last SENT codes, not the unsent value shown on the screen,
// so a recovery never makes an output jump to a value nobody pressed SEND for.
// The ON values (regs 26..33) are written BEFORE the enable mask (reg 25),
// because switching a channel ON loads its ON value.
bool sendNormalConfiguration() {
  const uint8_t cfg = 0x0C;   // CH1/2 voltage, CH3/4 current
  if (!writeRegister(1, cfg)) return false;


  uint8_t normal[8];
  for (uint8_t ch = 0; ch < 4; ++ch) {
    normal[ch * 2]     = (uint8_t)(sentCode[ch] >> 8);
    normal[ch * 2 + 1] = (uint8_t)sentCode[ch];
  }
  if (!writeRegisters(3, normal, sizeof(normal))) return false;


  uint8_t safe[9] = {FAILSAFE_MODE_DEFAULT, 0,0,0,0,0,0,0,0};
  if (!writeRegisters(11, safe, sizeof(safe))) return false;


  for (uint8_t i = 0; i < 4; ++i)                // ON values first ...
    if (!writeOnValue(i)) return false;
  if (!writeEnableMask()) return false;          // ... then the enable mask
  return true;
}


bool requestSlaveRecovery() {
  // Recovery is only requested after every normal and safe setting was written.
  if (!sendNormalConfiguration()) return false;
  uint8_t check[24];
  if (!readSlaveRegisters(check, sizeof(check))) return false;
  // Verify the two configuration bytes and fail-safe mode were accepted.
  if (check[0] != 0x0C || check[10] != FAILSAFE_MODE_DEFAULT) {
    Serial.println("AQ4 recovery pre-check mismatch");
    return false;
  }
  if (!writeRegister(20, RECOVERY_COMMAND)) return false;
  return true;
}


// Reads regs 1..24:
//   data[1]  reg 2  live alert bits
//   data[20] reg 21 status (bit0 comm fault, bit1 hardware fault, ...)
//   data[21] reg 22 + data[22] reg 23: latched hardware alert bits (the cause)
//   data[23] reg 24 low nibble = channels outputting, high nibble = channels enabled
// The hardware cause is shown FIRST, even when a comm fault is also latched,
// so the user always sees the real problem.
void serviceHeartbeat() {
  const uint32_t now = millis();
  if (now - lastHeartbeatMs < HEARTBEAT_INTERVAL_MS) return;
  lastHeartbeatMs = now;


  uint8_t data[24];
  if (!readSlaveRegisters(data, sizeof(data))) {
    if (++hbFailCount >= 3) {          // 3 failed heartbeats in a row (about 3 s)
      hbFailCount = 0;
      Wire.end();
      Wire.begin(SDA_PIN, SCL_PIN);
      Wire.setTimeOut(I2C_TIMEOUT_MS);
      Serial.println("AQ4: I2C driver restarted after repeated read failures");
    }
    aq4Online = false;
    commStatus = "AQ4: COMM LOST";
    if (!failsafeReported) {
      lastStatus = "Communication lost - slave fail-safe";
      failsafeReported = true;
      drawStatusArea();
    }
    drawCommStatus();
    return;
  }


  memcpy(slaveSnapshot, data, sizeof(data));
  Serial.print("AQ4 regs 1..24:");               // added for comparison with the Modbus sketch
  for (int i = 0; i < 24; i++) Serial.printf(" %02X", data[i]);
  Serial.println();
  hbFailCount = 0;
  aq4Online = true;


  const uint8_t status = data[20];
  const bool commFault = status & 0x01;
  const bool hwFault   = status & 0x02;
  hwLatch = (uint16_t)data[21] | ((uint16_t)data[22] << 8);
  const uint8_t newActive = data[23] & 0x0F;
  chEnabledMask = data[23] >> 4;


  if (hwFault) {
    commStatus = "HW FAULT " + describeHwLatch(hwLatch);
    lastStatus = String("Alert 0x") + String(hwLatch, HEX) +
                 (commFault ? " (+ comm fault latched)" : "");
  } else if (commFault) {
    commStatus = "AQ4: FAILSAFE (comm)";
  } else {
    commStatus = "AQ4: ONLINE";
  }


  if (commFault || hwFault) {
    // comm fault: retry every heartbeat; hardware fault: slower retry
    const uint32_t retryMs = commFault ? 0 : HW_RECOVERY_RETRY_MS;
    if (now - lastRecoveryMs >= retryMs) {
      lastRecoveryMs = now;
      bool ok = requestSlaveRecovery();
      if (!hwFault) lastStatus = ok ? "AQ4 recovery requested" : "AQ4 recovery failed";
      Serial.printf("AQ4 status=0x%02X latch=0x%04X active=0x%X recovery %s\n",
                    status, hwLatch, newActive, ok ? "sent" : "FAILED");
    }
    failsafeReported = true;
  } else if (failsafeReported) {
    lastStatus = "AQ4 online";
    failsafeReported = false;
  }


  if (newActive != chActiveMask) {      // channel buttons show which channels output
    chActiveMask = newActive;
    drawChannelButtons();
  }
  drawCommStatus();
  drawStatusArea();
}


void setup() {
  Serial.begin(115200);
  delay(300);


  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  delay(100);


  touch.begin();


  pinMode(PORT_RST, OUTPUT);
  digitalWrite(PORT_RST, HIGH);
  delay(100);


  SPI.begin(SCLK_PIN, MISO_PIN, MOSI_PIN);
  delay(200);
  SD.begin(SD_chipSelect);


  tft.init();
  tft.begin();
  tft.setRotation(0);
  W = tft.width();
  H = tft.height();
  tft.fillScreen(TFT_BLACK);


  buildLayout();
  drawScreen();


  for (uint8_t i = 0; i < 4; ++i) sentCode[i] = dacCodeFor(channels[i]);


  // Configure once at boot. If the slave has not booted yet, heartbeat
  // will detect it later; the slave retains safe defaults independently.
  if (sendNormalConfiguration()) lastStatus = "Initial AQ4 configuration sent";
  else lastStatus = "AQ4 not responding at startup";
  drawStatusArea();
  lastHeartbeatMs = millis() - HEARTBEAT_INTERVAL_MS;
}


void loop() {
  serviceHeartbeat();


  if (touch.available()) {
    unsigned long now = millis();
    if (now - lastTouchMs > TOUCH_DEBOUNCE_MS) {
      lastTouchMs = now;
      handleTouch(touch.data.x, touch.data.y);
    }
  }
}


// No bus-wide recovery pulses: this bus is shared with the touchscreen and
// potentially other peripherals. A timeout is reported and retried normally.
void write_channel(byte device_address, unsigned int channel, unsigned int value) {
  if (channel < 1 || channel > 4) return;
  uint8_t bytes[2] = {(uint8_t)(value >> 8), (uint8_t)value};
  uint8_t reg = (uint8_t)(1 + channel * 2);
  if (writeRegisters(reg, bytes, 2)) {
    sentCode[channel - 1] = (uint16_t)value;   // remember what the slave now holds
  } else {
    commStatus = "AQ4: TX ERROR";
    aq4Online = false;
  }
}


void config_dac(byte device_address, unsigned int c1, unsigned int c2,
                unsigned int c3, unsigned int c4) {
  uint8_t cfg = (uint8_t)((c4 << 3) | (c3 << 2) | (c2 << 1) | c1);
  if (!writeRegister(1, cfg)) {
    commStatus = "AQ4: CONFIG ERROR";
    aq4Online = false;
  }
}


// If the printed "Layout bottom margin" is negative on your screen,
// reduce chH and valueAreaH.
void buildLayout() {
  int margin = 8;

  int chW = (W - margin * 5) / 4;
  int chY = 55;
  int chH = 40;

  for (int i = 0; i < 4; i++) {
    chBtn[i] = {
      (int16_t)(margin + i * (chW + margin)),
      (int16_t)chY,
      (int16_t)chW,
      (int16_t)chH
    };
  }

  valueAreaTop = 101;
  valueAreaH = 55;

  int stepY = 162;
  int stepH = 36;

  int smallW = (W - margin * 3) / 2;

  btnMinus = {
    (int16_t)margin, (int16_t)stepY,
    (int16_t)smallW, (int16_t)stepH
  };

  btnPlus = {
    (int16_t)(margin * 2 + smallW), (int16_t)stepY,
    (int16_t)smallW, (int16_t)stepH
  };

  int sendY = 204;
  int sendH = 42;

  btnSend = {
    (int16_t)margin, (int16_t)sendY,
    (int16_t)(W - margin * 2), (int16_t)sendH
  };

  int ctlY = 252;
  int ctlH = 38;

  btnOnOff = {
    (int16_t)margin, (int16_t)ctlY,
    (int16_t)smallW, (int16_t)ctlH
  };

  btnSetDef = {
    (int16_t)(margin * 2 + smallW), (int16_t)ctlY,
    (int16_t)smallW, (int16_t)ctlH
  };

  statusAreaTop = 296;
  statusAreaH = 24;

  Serial.printf("Layout bottom margin=%d\n",
                H - (statusAreaTop + statusAreaH));
}


bool inRect(int16_t x, int16_t y, Rect r) {
  return x >= r.x && x <= r.x + r.w && y >= r.y && y <= r.y + r.h;
}


void handleTouch(int16_t x, int16_t y) {
  for (int i = 0; i < 4; i++) {
    if (inRect(x, y, chBtn[i])) { activeCh = i; drawScreen(); return; }
  }
  Channel &c = channels[activeCh];
  if (inRect(x, y, btnMinus)) { adjustValue(-c.step); return; }
  if (inRect(x, y, btnPlus)) { adjustValue(c.step); return; }
  if (inRect(x, y, btnSend)) { sendActiveChannel(); return; }
  if (inRect(x, y, btnOnOff)) { toggleActiveChannelOnOff(); return; }
  if (inRect(x, y, btnSetDef)) { setDefaultOnValue(); return; }
}


void adjustValue(float delta) {
  Channel &c = channels[activeCh];
  c.value += delta;
  if (c.value < c.minV) c.value = c.minV;
  if (c.value > c.maxV) c.value = c.maxV;
  drawValueArea();
}


// Switch the selected channel ON or OFF.
void toggleActiveChannelOnOff() {
  Channel &c = channels[activeCh];
  const bool turnOn = !chOn[activeCh];
  chOn[activeCh] = turnOn;


  bool ok = true;
  if (turnOn) {
    c.value = onValue[activeCh];                          // starts at its default ON value
    sentCode[activeCh] = codeFor(c, onValue[activeCh]);
    ok = writeOnValue(activeCh);                          // slave holds the current default
  }
  if (ok) ok = writeEnableMask();


  if (!ok) {                                              // keep the screen honest
    chOn[activeCh] = !turnOn;
    lastStatus = String(c.label) + ": ON/OFF write failed";
  } else {
    delay(20);                                            // let the slave main loop act
    bool known = refreshChannelState();
    if (!turnOn) {
      lastStatus = String(c.label) + " OFF (high impedance)";
    } else if (known && ((chActiveMask >> activeCh) & 1)) {
      lastStatus = String(c.label) + " ON = " + String(c.value, 2) + c.unit;
    } else {
      lastStatus = String(c.label) + " ON requested - NOT OUTPUT (fail-safe)";
    }
  }
  drawChannelButtons();
  drawValueArea();
  drawOnOffButtons();
  drawStatusArea();
}


// Stores the value on screen as the default ON value of the selected channel.
void setDefaultOnValue() {
  Channel &c = channels[activeCh];
  onValue[activeCh] = c.value;
  bool ok = writeOnValue(activeCh);
  lastStatus = ok ? String(c.label) + " default ON = " + String(c.value, 2) + c.unit
                  : String(c.label) + ": default write failed";
  drawValueArea();
  drawStatusArea();
}


// A write is acknowledged even in fail-safe or while the channel is OFF, so
// read the slave's channel state afterwards and tell the user the truth.
void sendActiveChannel() {
  Channel &c = channels[activeCh];
  uint16_t code = dacCodeFor(c);
  write_channel(DAC_ADDR, c.ioChannel, code);
  delay(15);                                  // let the slave main loop process the write


  uint8_t d[24];
  if (refreshChannelState(d)) {
    bool outputting = (chActiveMask >> (c.ioChannel - 1)) & 1;
    bool enabled    = (chEnabledMask >> (c.ioChannel - 1)) & 1;
    if (outputting) {
      lastStatus = String("Sent ") + c.label + " = " + String(c.value, 2) + c.unit;
    } else if (!enabled) {
      lastStatus = String(c.label) + " is OFF - value stored, switch ON to output";
    } else {
      bool hw = (d[20] & 0x02);
      lastStatus = String(c.label) + " NOT OUTPUT: " +
                   (hw ? "HW FAULT " + describeHwLatch(hwLatch) : String("fail-safe (comm)")) +
                   " - value stored";
    }
  } else {
    lastStatus = String(c.label) + ": sent, output state unknown";
  }
  Serial.printf("%s = %.2f%s | DAC=%u | %s\n", c.label, c.value, c.unit, code,
                lastStatus.c_str());
  drawChannelButtons();
  drawStatusArea();
  drawCommStatus();
}


void drawScreen() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_YELLOW);
  tft.setFreeFont(FSSB12);
  tft.setCursor(8, 20);
  tft.print("NORVI-X-AQ4");
  drawChannelButtons();
  drawValueArea();
  drawStepButtons();
  drawSendButton();
  drawOnOffButtons();
  drawStatusArea();
  drawCommStatus();
}


// Border: green = outputting, red = enabled but in fail-safe, grey = switched OFF.
void drawChannelButtons() {
  for (int i = 0; i < 4; i++) {
    bool active = (i == activeCh);
    bool outputting = (chActiveMask >> i) & 1;
    uint16_t border = !chOn[i] ? TFT_LIGHTGREY : (outputting ? TFT_GREEN : TFT_RED);
    uint16_t fill = active ? TFT_BLUE : TFT_DARKGREY;
    tft.fillRoundRect(chBtn[i].x, chBtn[i].y, chBtn[i].w, chBtn[i].h, 6, fill);
    tft.drawRoundRect(chBtn[i].x, chBtn[i].y, chBtn[i].w, chBtn[i].h, 6, border);
    tft.drawRoundRect(chBtn[i].x + 1, chBtn[i].y + 1, chBtn[i].w - 2, chBtn[i].h - 2, 5, border);
    tft.setTextColor(TFT_WHITE);
    tft.setFreeFont(FSSB9);
    int16_t tw = tft.textWidth(channels[i].label);
    tft.setCursor(chBtn[i].x + (chBtn[i].w - tw) / 2, chBtn[i].y + chBtn[i].h / 2 - 6);
    tft.print(channels[i].label);
  }
}


void drawValueArea() {
  tft.fillRect(0, valueAreaTop, W, valueAreaH, TFT_BLACK);

  Channel &c = channels[activeCh];
  const bool on = chOn[activeCh];

  char buf[24];

  if (on)
    snprintf(buf, sizeof(buf), "%.2f %s", c.value, c.unit);
  else
    snprintf(buf, sizeof(buf), "OFF");

  tft.setTextColor(on ? TFT_GREEN : TFT_DARKGREY);
  tft.setFreeFont(FSSB24);

  int16_t tw = tft.textWidth(buf);

  tft.setCursor((W - tw) / 2, valueAreaTop + 30);
  tft.print(buf);

  char rangeBuf[48];

  snprintf(rangeBuf, sizeof(rangeBuf),
           "%.0f-%.0f %s  ON default: %.2f",
           c.minV, c.maxV, c.unit, onValue[activeCh]);

  tft.setTextColor(TFT_LIGHTGREY);
  tft.setFreeFont(FSS9);

  tw = tft.textWidth(rangeBuf);

  tft.setCursor((W - tw) / 2, valueAreaTop + 52);
  tft.print(rangeBuf);
}


void drawStepButtons() {
  tft.fillRoundRect(btnMinus.x, btnMinus.y, btnMinus.w, btnMinus.h, 6, TFT_RED);
  tft.drawRoundRect(btnMinus.x, btnMinus.y, btnMinus.w, btnMinus.h, 6, TFT_WHITE);
  tft.fillRoundRect(btnPlus.x, btnPlus.y, btnPlus.w, btnPlus.h, 6, TFT_GREEN);
  tft.drawRoundRect(btnPlus.x, btnPlus.y, btnPlus.w, btnPlus.h, 6, TFT_WHITE);
  tft.setTextColor(TFT_WHITE);
  tft.setFreeFont(FSSB18);
  centerText("-", btnMinus);
  centerText("+", btnPlus);
}


void drawSendButton() {
  tft.fillRoundRect(btnSend.x, btnSend.y, btnSend.w, btnSend.h, 8, TFT_ORANGE);
  tft.drawRoundRect(btnSend.x, btnSend.y, btnSend.w, btnSend.h, 8, TFT_WHITE);
  tft.setTextColor(TFT_BLACK);
  tft.setFreeFont(FSSB12);
  centerText("SEND", btnSend);
}


void drawOnOffButtons() {
  const bool on = chOn[activeCh];

  uint16_t btnColor = on ? TFT_RED : TFT_DARKGREEN;

  tft.fillRoundRect(
    btnOnOff.x, btnOnOff.y,
    btnOnOff.w, btnOnOff.h,
    6, btnColor
  );

  tft.drawRoundRect(
    btnOnOff.x, btnOnOff.y,
    btnOnOff.w, btnOnOff.h,
    6, TFT_WHITE
  );

  tft.setTextColor(TFT_WHITE);
  tft.setFreeFont(FSSB9);

  centerText(on ? "TURN OFF" : "TURN ON", btnOnOff);

  // SET DEFAULT button
  tft.fillRoundRect(
    btnSetDef.x, btnSetDef.y,
    btnSetDef.w, btnSetDef.h,
    6, TFT_NAVY
  );

  tft.drawRoundRect(
    btnSetDef.x, btnSetDef.y,
    btnSetDef.w, btnSetDef.h,
    6, TFT_WHITE
  );

  tft.setTextColor(TFT_WHITE);
  tft.setFreeFont(FSS9);

  centerText("SET DEFAULT", btnSetDef);
}


void drawStatusArea() {
  tft.fillRect(0, statusAreaTop, W, statusAreaH, TFT_BLACK);
  tft.setTextColor(TFT_CYAN);
  tft.setFreeFont(FSS9);
  tft.setCursor(8, statusAreaTop + 14);
  tft.print(lastStatus);
}


void drawCommStatus() {
  if (W == 0) return;
  tft.fillRect(0, 31, W, 18, TFT_BLACK);
  tft.setFreeFont(FSS9);
  tft.setTextColor(aq4Online ? TFT_GREEN : TFT_RED);
  tft.setCursor(8, 45);
  tft.print(commStatus);
}


void centerText(const char* txt, Rect r) {
  int16_t tw = tft.textWidth(txt);
  tft.setCursor(r.x + (r.w - tw) / 2, r.y + r.h / 2 + 5);
  tft.print(txt);
}