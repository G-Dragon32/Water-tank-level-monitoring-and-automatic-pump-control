/*
  Tram bom: giam sat muc nuoc & dieu khien bom
  Board : ESP32-C3 SuperMini (Arduino IDE: "ESP32C3 Dev Module", USB CDC On Boot: Enabled)
  Thu vien: Adafruit GFX Library, Adafruit ST7735 and ST7789 Library
  Man hinh: ST7789 240x320 SPI
*/
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// ====== CHAN (theo TramBom.kicad_sch) ======
const int PIN_ADC_LEVEL = 1;
const int PIN_ADC_LOW   = 2;   // chan strapping! neu chuyen day sang GPIO0 thi sua thanh 0
const int PIN_ADC_HIGH  = 4;
const int PIN_PWM       = 5;
const int PIN_RELAY     = 6;
const int PIN_LED_PUMP  = 7;
const int PIN_BOOT      = 9;   // nut BOOT tren board: nhan de xoa loi
const int PIN_TFT_CS    = 3;
const int PIN_TFT_RST   = 8;
const int PIN_TFT_DC    = 21;
const int PIN_TFT_MOSI  = 10;
const int PIN_TFT_SCK   = 20;

// ====== CAU HINH ======
const bool PUMP_FILL = true;   // true: bom VAO (can thi bat) | false: bom RA (day thi bat)

// Bang hieu chinh {mV ADC_LEVEL, % nuoc}: xep mV va % tang dan, it nhat 2 diem.
// Giua cac diem: noi suy thang. Ngoai bang: keo dai doan o dau/cuoi.
struct CalPoint { int mv; int pct; };
const CalPoint CAL[] = {
  { 800, 20},
  {1000, 50},
};
const int CAL_N = sizeof(CAL) / sizeof(CAL[0]);
const int POT_FULL_MV   = 2500;   // mV bien tro ung voi 100%
const int MIN_GAP_PCT   = 5;      // HIGH phai lon hon LOW it nhat bay nhieu %
const bool TFT_INVERT   = true;   // mau bi dao (nen den thanh trang) -> doi thanh false

const unsigned long BOOT_SETTLE_MS = 3000;    // cho mach do on dinh
const unsigned long CONFIRM_MS     = 2000;    // dieu kien phai giu lien tuc moi doi trang thai
const unsigned long MIN_OFF_MS     = 10000;   // nghi toi thieu giua 2 lan bom
const unsigned long MAX_RUN_MS     = 120000;  // bom lau hon -> bao loi -> chinh theo be that

const unsigned long SAMPLE_MS  = 100;
const unsigned long DISPLAY_MS = 500;

// ====== BIEN ======
Adafruit_ST7789 tft(&SPI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);

int levelMv = 0, levelPct = 0, lowPct = 0, highPct = 0;
float levelFilt = -1, lowFilt = -1, highFilt = -1;

bool pumpOn = false;
bool faultTimeout = false;
bool faultSetting = false;
unsigned long pumpStartMs = 0, pumpStopMs = 0, condStartMs = 0;
bool condActive = false;
unsigned long lastSampleMs = 0, lastDisplayMs = 0;

// ====== HAM ======
void startExcitation() {   // xung vuong 1 kHz, duty 50%
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM, 1000, 10);
  ledcWrite(PIN_PWM, 512);
#else
  ledcSetup(0, 1000, 10);
  ledcAttachPin(PIN_PWM, 0);
  ledcWrite(0, 512);
#endif
}

void setPump(bool on) {
  if (on == pumpOn) return;
  pumpOn = on;
  digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  digitalWrite(PIN_LED_PUMP, on ? HIGH : LOW);
  if (on) pumpStartMs = millis();
  else    pumpStopMs = millis();
}

int readMv(int pin) {   // trung binh ~10 ms (khoang 10 chu ky PWM)
  uint32_t sum = 0;
  for (int i = 0; i < 100; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(97);
  }
  return sum / 100;
}

float smooth(float old, int val) {
  return (old < 0) ? val : old + 0.2f * (val - old);
}

int toPct(float mv, int fullMv) {
  return constrain((int)(mv * 100.0f / fullMv + 0.5f), 0, 100);
}

int levelToPct(float mv) {
  int i = 0;
  while (i < CAL_N - 2 && mv > CAL[i + 1].mv) i++;   // chon doan chua mv
  float pct = CAL[i].pct + (mv - CAL[i].mv) * (CAL[i + 1].pct - CAL[i].pct)
                           / (float)(CAL[i + 1].mv - CAL[i].mv);
  return constrain((int)floorf(pct + 0.5f), 0, 100);
}

void readInputs() {
  levelFilt = smooth(levelFilt, readMv(PIN_ADC_LEVEL));
  lowFilt   = smooth(lowFilt,   readMv(PIN_ADC_LOW));
  highFilt  = smooth(highFilt,  readMv(PIN_ADC_HIGH));
  levelMv  = (int)levelFilt;
  levelPct = levelToPct(levelFilt);
  lowPct   = toPct(lowFilt,   POT_FULL_MV);
  highPct  = toPct(highFilt,  POT_FULL_MV);
}

void controlPump() {
  unsigned long now = millis();

  faultSetting = (highPct - lowPct) < MIN_GAP_PCT;
  if (faultSetting || faultTimeout) {
    setPump(false);
    condActive = false;
    return;
  }

  if (pumpOn && now - pumpStartMs >= MAX_RUN_MS) {
    faultTimeout = true;      // can nguon nuoc, dut day que do, bom hong...
    setPump(false);
    condActive = false;
    return;
  }

  bool wantOn  = PUMP_FILL ? (levelPct <= lowPct)  : (levelPct >= highPct);
  bool wantOff = PUMP_FILL ? (levelPct >= highPct) : (levelPct <= lowPct);
  bool change  = pumpOn ? wantOff : wantOn;

  if (!change) { condActive = false; return; }
  if (!condActive) { condActive = true; condStartMs = now; }
  if (now - condStartMs < CONFIRM_MS) return;
  if (!pumpOn && pumpStopMs != 0 && now - pumpStopMs < MIN_OFF_MS) return;

  setPump(!pumpOn);
  condActive = false;
}

void drawStatic() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(3);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(70, 8);
  tft.print("TRAM BOM");
  tft.drawRect(250, 50, 50, 150, ST77XX_WHITE);
}

void drawValues() {
  char buf[24];
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);   // co mau nen de khong nhay
  tft.setTextSize(3);
  snprintf(buf, sizeof(buf), "MUC : %3d%%", levelPct);
  tft.setCursor(12, 60);  tft.print(buf);
  tft.setTextSize(2);
  snprintf(buf, sizeof(buf), "ADC : %4d mV", levelMv);
  tft.setCursor(12, 98);  tft.print(buf);
  snprintf(buf, sizeof(buf), "LOW : %3d%%", lowPct);
  tft.setCursor(12, 128); tft.print(buf);
  snprintf(buf, sizeof(buf), "HIGH: %3d%%", highPct);
  tft.setCursor(12, 154); tft.print(buf);

  // cot muc nuoc + vach LOW / HIGH
  int h = levelPct * 146 / 100;
  tft.fillRect(252, 52, 46, 146 - h, ST77XX_BLACK);
  tft.fillRect(252, 198 - h, 46, h, ST77XX_BLUE);
  tft.drawFastHLine(252, 197 - lowPct * 145 / 100, 46, ST77XX_YELLOW);
  tft.drawFastHLine(252, 197 - highPct * 145 / 100, 46, ST77XX_RED);

  const char *msg; uint16_t color;
  if (faultTimeout)      { msg = "LOI: QUA GIO ";  color = ST77XX_RED; }
  else if (faultSetting) { msg = "LOI: LOW/HIGH";  color = ST77XX_ORANGE; }
  else if (pumpOn)       { msg = "BOM: DANG CHAY"; color = ST77XX_GREEN; }
  else                   { msg = "BOM: TAT";       color = ST77XX_WHITE; }
  snprintf(buf, sizeof(buf), "%-14s", msg);
  tft.setTextSize(3);
  tft.setTextColor(color, ST77XX_BLACK);
  tft.setCursor(12, 210); tft.print(buf);
}

void setup() {
  // tat relay truoc tien
  digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_LED_PUMP, LOW);
  pinMode(PIN_LED_PUMP, OUTPUT);
  pinMode(PIN_BOOT, INPUT_PULLUP);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  startExcitation();

  SPI.begin(PIN_TFT_SCK, -1, PIN_TFT_MOSI, -1);   // khong dung MISO
  tft.init(240, 320);                             // kich thuoc goc cua tam nen
  tft.setSPISpeed(27000000);
  tft.invertDisplay(TFT_INVERT);
  tft.setRotation(1);                             // ngang 320x240
  drawStatic();
}

void loop() {
  unsigned long now = millis();

  if (faultTimeout && digitalRead(PIN_BOOT) == LOW) {
    faultTimeout = false;
    pumpStopMs = now;
  }

  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    readInputs();
    if (now >= BOOT_SETTLE_MS) controlPump();
  }

  if (now - lastDisplayMs >= DISPLAY_MS) {
    lastDisplayMs = now;
    drawValues();
    Serial.printf("level=%d mV (%d%%)  low=%d%% (%d mV)  high=%d%% (%d mV)  pump=%d  loi=%d%d\n",
                  levelMv, levelPct, lowPct, (int)lowFilt, highPct, (int)highFilt,
                  pumpOn, faultTimeout, faultSetting);
  }
}
