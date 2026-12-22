/*
 * UAZ Patriot CAN Sniffer — standalone firmware
 * ESP32-C3 Super Mini, SSD1306 128x64 (I2C), Encoder+button, Buzzer
 * CAN: TX=GPIO0, RX=GPIO1 (500K, LISTEN_ONLY)
 *
 * TEST_MODE = 1 → на столе, генерим симулированные CAN-кадры
 * TEST_MODE = 0 → в машине, реальная шина через TWAI
 *
 * Arduino IDE:
 *   Board: ESP32C3 Dev Module
 *   USB CDC On Boot: Enabled   (Serial over USB для дампа)
 *
 * Логика шага:
 *   1. Энкодер — выбрать шаг (01..20)
 *   2. Клик — "DO NOT TOUCH!" 2.5с (QUIET): фильтр фонового шума
 *   3. Двойной писк — REC: выполнить действие
 *   4. Клик — сохранить в NVS, показать попадания (энкодер листает),
 *      ещё клик — следующий шаг
 *   5. Удержание кнопки > 0.6с — выгрузка всех шагов в Serial 115200
 */

#include <Wire.h>
#include <U8g2lib.h>
#include "driver/twai.h"
#include <Preferences.h>

// ==================== CONFIG ====================
enum { SDA_PIN=4, SCL_PIN=5, BUZZER_PIN=3, ENC_CLK=10, ENC_DT=20, ENC_SW=9 };
static constexpr gpio_num_t CAN_TX = GPIO_NUM_0;
static constexpr gpio_num_t CAN_RX = GPIO_NUM_1;
static constexpr uint8_t OLED_ADDR = 0x3C;

#define ENC_PER_CLICK       4   // квадратурных переходов на 1 детент
#define ENC_LOCK_MS         30  // антидребезг энкодера
#define INVERT_ENCODER      0   // 1 = инвертировать вращение
#define MARK_NEW_ID_AS_HIT  1   // новые ID в REC считать событием
#define TEST_MODE           1   // 1 = симуляция CAN для стола, 0 = авто

// ==================== DISPLAY / PREFS ====================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
Preferences prefs;

// ==================== STEP TABLE ====================
struct StepDef { const char* title; const char* hint; uint8_t mode; };

const StepDef steps[] = {
  // --- ЭТАП 1: ЗАЖИГАНИЕ ВКЛ, МОТОР ЗАГЛУШЕН ---
  {"01. BRAKE",      "Press BRAKE 10x",      0},
  {"02. CLUTCH",     "Press CLUTCH 10x",     0},
  {"03. GAS & TPS",  "Engine OFF: GAS 10x",  0},
  {"04. HANDBRAKE",  "Handbrake up/down 5x", 0},
  {"05. LIGHTS",     "Side/Low/High beam",   0},
  {"06. BLINKERS",   "L / R / Hazard",       0},
  {"07. DOORS",      "Open/Close driver",    0},
  // --- ЭТАП 2: ЗАПУСК И ХОЛОСТОЙ ---
  {"08. START/IDLE", "Start engine 0->800",  0},
  {"09. STEERING",   "LEFT->RIGHT 10x",      0},
  {"10. 4WD MODE",   "2H->4H->4L (5x)",      0},
  {"11. REAR LOCK",  "DiffLock ON/OFF",      0},
  {"12. REVERSE",    "Gear R in/out 5x",     0},
  {"13. ESP/CRUISE", "ESP / Cruise btns",    0},
  // --- ЭТАП 3: ОБОРОТЫ И НАГРУЗКА ---
  {"14. RPM 2000",   "Hold 2000 RPM",        0},
  {"15. RPM 3000",   "Hold 3000 RPM",        0},
  {"16. FUEL CUT",   "Rev 3000 -> drop",     0},
  // --- ЭТАП 4: СТАТИКА (запиши цифры с приборки) ---
  {"17. COOLANT T",  "Note temp & Click",    1},
  {"18. VOLTAGE",    "Note volts & Click",   1},
  {"19. FUEL LEVEL", "Note fuel & Click",    1},
  // --- ЭТАП 5: В ДВИЖЕНИИ ---
  {"20. SPEED 0-40", "Drive 0->40->0",       0}
};
const int TOTAL_STEPS = sizeof(steps) / sizeof(steps[0]);

// ==================== CAPTURE BUFFER ====================
struct CanSlot {
  uint32_t id;
  uint8_t dlc;
  uint8_t base[8];     // снимок в покое
  uint8_t cur[8];      // текущий кадр
  uint8_t minVal[8];   // минимум в REC
  uint8_t maxVal[8];   // максимум в REC
  uint8_t snapPeak[8]; // кадр в момент достижения экстремума
  bool isNoise[8];     // шумит сам по себе в QUIET
  bool changed[8];     // изменился в REC
};
CanSlot slots[64];
uint8_t slotCount = 0;

enum State { ST_MENU, ST_WAIT_QUIET, ST_RECORD, ST_RESULT, ST_DUMP };
State state = ST_MENU;
int curStep = 0;
int resScroll = 0;
uint32_t timerMs = 0;
uint32_t lastFrameMs = 0;
uint32_t frameCount = 0;

// ==================== ENCODER / BUTTON ====================
volatile int encSteps = 0;
volatile uint8_t encPrev = 0;
bool lastSw = HIGH;
uint32_t swDeb = 0, swDownMs = 0, encLockMs = 0;

void IRAM_ATTR onEnc() {
  static const int8_t t[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  uint8_t c = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  encSteps += t[(encPrev << 2) | c];
  encPrev = c;
}

void beep(uint16_t f, uint16_t ms) { tone(BUZZER_PIN, f, ms); }

// ==================== CAN ====================
void initCAN() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK) twai_start();
}

void resetCapture() {
  slotCount = 0;
  memset(slots, 0, sizeof(slots));
  resScroll = 0;
}

void processFrame(uint32_t id, uint8_t dlc, const uint8_t* d) {
  lastFrameMs = millis();
  frameCount++;

  if (state != ST_WAIT_QUIET && state != ST_RECORD) return;
  if (dlc > 8) dlc = 8;

  int idx = -1;
  for (uint8_t i = 0; i < slotCount; i++) {
    if (slots[i].id == id) { idx = i; break; }
  }

  if (idx == -1 && slotCount < 64) {
    idx = slotCount++;
    slots[idx].id = id;
    slots[idx].dlc = dlc;
    for (uint8_t b = 0; b < dlc; b++) {
      uint8_t v = d[b];
      slots[idx].base[b] = v;
      slots[idx].cur[b] = v;
      slots[idx].minVal[b] = v;
      slots[idx].maxVal[b] = v;
      slots[idx].snapPeak[b] = v;
      if (state == ST_RECORD && MARK_NEW_ID_AS_HIT) slots[idx].changed[b] = true;
    }
    return;
  }

  if (idx != -1) {
    slots[idx].dlc = dlc;
    bool extreme = false;
    for (uint8_t b = 0; b < dlc; b++) {
      uint8_t v = d[b];
      slots[idx].cur[b] = v;

      if (state == ST_WAIT_QUIET) {
        if (v != slots[idx].base[b]) slots[idx].isNoise[b] = true;
      } else if (state == ST_RECORD) {
        if (!slots[idx].isNoise[b]) {
          if (v != slots[idx].base[b]) slots[idx].changed[b] = true;
          if (v < slots[idx].minVal[b]) { slots[idx].minVal[b] = v; extreme = true; }
          if (v > slots[idx].maxVal[b]) { slots[idx].maxVal[b] = v; extreme = true; }
        }
      }
    }
    if (extreme) memcpy(slots[idx].snapPeak, d, dlc);
  }
}

// ==================== NVS SAVE / DUMP ====================
void saveStepToNVS(int stepIdx) {
  String report = "";
  int savedIds = 0;

  if (steps[stepIdx].mode == 0) {
    for (uint8_t i = 0; i < slotCount; i++) {
      bool hasHit = false;
      String bInfo = "";
      for (uint8_t b = 0; b < slots[i].dlc; b++) {
        if (!slots[i].isNoise[b] && slots[i].changed[b]) {
          hasHit = true;
          char tmp[40];
          snprintf(tmp, sizeof(tmp), "B%d[%02X->%02X..%02X] ", b,
                   slots[i].base[b], slots[i].minVal[b], slots[i].maxVal[b]);
          bInfo += tmp;
        }
      }
      if (hasHit && savedIds < 10) {
        char line[160];
        snprintf(line, sizeof(line),
                 "0x%03X | %s| RAW:%02X %02X %02X %02X %02X %02X %02X %02X\n",
                 (unsigned int)slots[i].id, bInfo.c_str(),
                 slots[i].snapPeak[0], slots[i].snapPeak[1], slots[i].snapPeak[2], slots[i].snapPeak[3],
                 slots[i].snapPeak[4], slots[i].snapPeak[5], slots[i].snapPeak[6], slots[i].snapPeak[7]);
        report += line;
        savedIds++;
      }
    }
  } else {
    for (uint8_t i = 0; i < slotCount; i++) {
      bool hasClean = false;
      for (uint8_t b = 0; b < slots[i].dlc; b++) {
        if (!slots[i].isNoise[b] && slots[i].cur[b] != 0x00 && slots[i].cur[b] != 0xFF)
          hasClean = true;
      }
      if (hasClean && savedIds < 25) {
        char line[64];
        snprintf(line, sizeof(line), "0x%03X: %02X %02X %02X %02X %02X %02X %02X %02X\n",
                 (unsigned int)slots[i].id,
                 slots[i].cur[0], slots[i].cur[1], slots[i].cur[2], slots[i].cur[3],
                 slots[i].cur[4], slots[i].cur[5], slots[i].cur[6], slots[i].cur[7]);
        report += line;
        savedIds++;
      }
    }
  }

  if (savedIds == 0) report = "No clean signals captured.\n";

  prefs.begin("uaz_bk", false);
  String key = "s" + String(stepIdx);
  prefs.putString(key.c_str(), report);
  prefs.end();
}

void dumpAllToSerial() {
  Serial.println("\n================ UAZ PATRIOT CAN DUMP FOR BC ================");
  prefs.begin("uaz_bk", true);
  for (int i = 0; i < TOTAL_STEPS; i++) {
    String key = "s" + String(i);
    String val = prefs.getString(key.c_str(), "Not recorded\n");
    Serial.print("=== ");
    Serial.print(steps[i].title);
    Serial.println(" ===");
    Serial.print(val);
  }
  prefs.end();
  Serial.println("=============================================================\n");
}

// ==================== TEST MODE SIMULATION ====================
#if TEST_MODE
static uint32_t simLastMs = 0;
static uint16_t simTick = 0;
static void simulateTestFrames() {
  if (state != ST_WAIT_QUIET && state != ST_RECORD) return;
  uint32_t now = millis();
  if (now - simLastMs < 60) return;
  simLastMs = now;
  simTick++;

  // B7 в 0x180 — "счётчик", всегда меняется → должен отсеяться фильтром шума
  uint8_t d180[8] = {0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, (uint8_t)(simTick & 0xFF)};
  uint8_t d2B0[8] = {0,0,0,0,0,0,0,0};
  uint8_t d35B[8] = {0,0,0,0,0,0,0,0};
  uint8_t d3E8[8] = {0,0,0,0,0,0,0,0};

  if (state == ST_RECORD) {
    if (curStep == 2) {                       // 03. GAS & TPS
      d180[3] = (uint8_t)((simTick * 8) & 0xFF);
      d180[4] = (uint8_t)((simTick * 4) & 0xFF);
    } else if (curStep == 8) {                // 09. STEERING
      int16_t s = (int16_t)(((simTick * 40) % 360) - 180);
      d2B0[0] = (uint8_t)((s >> 8) & 0xFF);
      d2B0[1] = (uint8_t)(s & 0xFF);
      d2B0[2] = (uint8_t)abs((int)((simTick * 3) % 120));
    } else if (curStep == 13 || curStep == 14) { // RPM 2000 / 3000
      d180[0] = (uint8_t)((simTick * 6) & 0xFF);
    } else if (curStep == 19) {               // 20. SPEED 0-40
      d180[1] = (uint8_t)((simTick * 3) & 0xFF);
    } else if (curStep == 0 || curStep == 1) { // BRAKE / CLUTCH
      d35B[4] = (uint8_t)(simTick & 1);
      d35B[5] = (uint8_t)((simTick >> 1) & 1);
    } else if (curStep == 9) {                // 10. 4WD
      d3E8[0] = (uint8_t)(simTick % 3);
    }
  }

  processFrame(0x180, 8, d180);
  processFrame(0x2B0, 8, d2B0);
  processFrame(0x35B, 8, d35B);
  processFrame(0x3E8, 8, d3E8);
}
#endif

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  encPrev = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), onEnc, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), onEnc, CHANGE);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  display.setI2CAddress(OLED_ADDR * 2);
  display.begin();

#if !TEST_MODE
  initCAN();
#endif
  lastFrameMs = millis();
  beep(1200, 80);
}

// ==================== LOOP ====================
void loop() {
#if !TEST_MODE
  uint32_t alerts = 0;
  if (twai_read_alerts(&alerts, 0) == ESP_OK) {
    if (alerts & TWAI_ALERT_BUS_OFF)       twai_initiate_recovery();
    if (alerts & TWAI_ALERT_BUS_RECOVERED) twai_start();
  }

  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (!rx.rtr) processFrame(rx.identifier, rx.data_length_code, rx.data);
  }
#else
  simulateTestFrames();
#endif

  uint32_t now = millis();

  // QUIET -> REC через 2.5 с
  if (state == ST_WAIT_QUIET && (now - timerMs > 2500)) {
    state = ST_RECORD;
    beep(1500, 80);
    delay(100);
    beep(2000, 120);
  }

  // Энкодер: 1 щелчок = 1 действие
  if (now > encLockMs) {
    noInterrupts();
    int st = encSteps;
    if (st >= ENC_PER_CLICK || st <= -ENC_PER_CLICK) {
      int cl = st / ENC_PER_CLICK;
      encSteps -= cl * ENC_PER_CLICK;
      interrupts();
      int dir = (cl > 0 ? 1 : -1);
#if INVERT_ENCODER
      dir = -dir;
#endif
      encLockMs = now + ENC_LOCK_MS;

      if (state == ST_MENU) curStep = (curStep + dir + TOTAL_STEPS) % TOTAL_STEPS;
      else if (state == ST_RESULT) resScroll += dir;
    } else {
      interrupts();
    }
  }

  // Кнопка энкодера
  bool sw = digitalRead(ENC_SW);
  if (sw != lastSw && now - swDeb > 30) {
    swDeb = now;
    lastSw = sw;
    if (sw == LOW) {
      swDownMs = now;
    } else {
      if (now - swDownMs > 600) {
        dumpAllToSerial();
        state = ST_DUMP;
        beep(1800, 200);
      } else {
        if (state == ST_MENU) {
          resetCapture();
          state = ST_WAIT_QUIET;
          timerMs = now;
          beep(900, 80);
        } else if (state == ST_RECORD) {
          saveStepToNVS(curStep);
          state = ST_RESULT;
          beep(1400, 120);
        } else if (state == ST_RESULT || state == ST_DUMP) {
          curStep = (curStep + 1) % TOTAL_STEPS;
          state = ST_MENU;
          beep(1000, 60);
        }
      }
    }
  }

  // ---------- Отрисовка ----------
  display.clearBuffer();
  display.setFont(u8g2_font_5x7_tf);

  if (state == ST_MENU) {
    bool busOk = (now - lastFrameMs) < 1500;
    char hdr[32];
    snprintf(hdr, sizeof(hdr), "BC SNIFFER [%d/%d]", curStep + 1, TOTAL_STEPS);
    display.drawStr(2, 8, hdr);
    display.drawStr(114, 8, busOk ? "OK" : "--");
    display.drawHLine(0, 10, 128);

    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(4, 26, steps[curStep].title);
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(4, 40, steps[curStep].hint);
    display.drawStr(2, 62, "1x:Start  Hold:Dump");
  }
  else if (state == ST_WAIT_QUIET) {
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(16, 28, "DO NOT TOUCH!");
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(16, 44, "Filtering noise 2.5s...");

    int pct = constrain((int)((now - timerMs) * 100 / 2500), 0, 100);
    display.drawFrame(16, 52, 96, 8);
    display.drawBox(18, 54, (int)(92 * pct / 100), 4);
  }
  else if (state == ST_RECORD) {
    char hdr[32];
    snprintf(hdr, sizeof(hdr), "REC: %s", steps[curStep].title);
    display.drawStr(2, 8, hdr);
    display.drawHLine(0, 10, 128);
    display.drawStr(4, 24, steps[curStep].hint);

    int hits = 0;
    for (uint8_t i = 0; i < slotCount; i++) {
      for (uint8_t b = 0; b < slots[i].dlc; b++) {
        if (!slots[i].isNoise[b] && slots[i].changed[b]) hits++;
      }
    }
    char cntStr[28];
    if (steps[curStep].mode == 0) snprintf(cntStr, sizeof(cntStr), "Clean matches: %d", hits);
    else snprintf(cntStr, sizeof(cntStr), "Static IDs: %d", slotCount);

    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(4, 42, cntStr);
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(2, 62, "Click to SAVE & NEXT");
  }
  else if (state == ST_RESULT) {
    struct Hit { uint8_t s; uint8_t b; };
    Hit hits[64];
    uint8_t hitCnt = 0;
    for (uint8_t i = 0; i < slotCount; i++) {
      for (uint8_t b = 0; b < slots[i].dlc; b++) {
        if (!slots[i].isNoise[b] && slots[i].changed[b] && hitCnt < 64) hits[hitCnt++] = {i, b};
      }
    }

    char hdr[32];
    snprintf(hdr, sizeof(hdr), "SAVED! Found: %d", steps[curStep].mode == 0 ? hitCnt : slotCount);
    display.drawStr(2, 8, hdr);
    display.drawHLine(0, 10, 128);

    if (steps[curStep].mode == 1) {
      display.setFont(u8g2_font_6x10_tf);
      display.drawStr(6, 30, "SNAPSHOT SAVED!");
      display.setFont(u8g2_font_5x7_tf);
      display.drawStr(6, 44, "Write down gauge value");
    } else if (hitCnt == 0) {
      display.setFont(u8g2_font_6x10_tf);
      display.drawStr(14, 34, "NO CHANGES FOUND");
    } else {
      if (resScroll < 0) resScroll = hitCnt - 1;
      if (resScroll >= hitCnt) resScroll = 0;
      CanSlot &s = slots[hits[resScroll].s];
      uint8_t b = hits[resScroll].b;

      display.setFont(u8g2_font_6x10_tf);
      char l1[28];
      snprintf(l1, sizeof(l1), "ID: 0x%03X  Byte: B%d", (unsigned int)s.id, b);
      display.drawStr(4, 25, l1);

      char l2[28];
      snprintf(l2, sizeof(l2), "%02X -> %02X..%02X (%d..%d)",
               s.base[b], s.minVal[b], s.maxVal[b], s.minVal[b], s.maxVal[b]);
      display.drawStr(4, 40, l2);
    }

    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(2, 62, "Turn:View | 1x:Next Step");
  }
  else if (state == ST_DUMP) {
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(12, 28, "DUMPED TO SERIAL!");
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(14, 44, "Copy log from Terminal");
    display.drawStr(2, 62, "1x: Back to Menu");
  }

  display.sendBuffer();
  delay(20);
}
