// =====================================================================
//  E-BIKE DASH  •  Fardriver ND72280 (BLE) + NV3007 2.79" + LVGL 8.3
//  Бортовой компьютер электромопеда на ESP32-WROOM-32
//
//  ПИНЫ:  SCK=18  MOSI=23  DC=14  CS=5  RST=4  BL=21 (ШИМ 2 кГц, прямой)
//         Энкодер KY-040: A=25  B=26  BTN=27
//
//  ВОЗМОЖНОСТИ (кратко; полное описание — в README.md, история версий —
//  в CHANGELOG.md; в самом скетче история версий НЕ ведётся):
//   * Экраны RIDE / НАСТРОЙКИ / ДАННЫЕ / СВЯЗЬ / СООБЩЕНИЯ и экран
//     выбора контроллера; все надписи — на русском.
//   * Телеметрия Fardriver по BLE: скорость, напряжение, ток, мощность,
//     температуры, передача, заряд; пробег/максимум/среднее/пики/одометр.
//   * Пробег, максимум, среднее, пики и одометр сохраняются в NVS —
//     переживают выключение питания; сброс — из меню или из приложения.
//   * Привязка к контроллеру по MAC-адресу: два одинаковых мопеда с
//     одинаковыми Fardriver больше не переключаются случайно.
//   * BLE-сервер для телефона: уведомления, входящие звонки, часы, заряд
//     батареи, резервное копирование/восстановление параметров, сбросы.
//
//  СБОРКА (подробно — README.md, «Требования к сборке»):
//   * ESP32 Dev Module, ядро arduino-esp32 3.x, NimBLE-Arduino master,
//     LVGL 8.3.x, Arduino_GFX master (класс Arduino_NV3007).
//   * lv_conf.h: LV_COLOR_DEPTH 16, LV_MEM_SIZE 48–64K, montserrat_14/24.
//   * В папке скетча рядом с .ino: speed_120.h, rus14.h, rus24.h, rus32.h.
//
//  ОТЛАДКА ПО SERIAL (115200): [BOOT] ..., ENC: ..., FD: ..., NTF: ...
// =====================================================================
#include <Arduino.h>
#include <lvgl.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_system.h>
#include <time.h>          // gmtime_r для времени сообщений

// ================= ШРИФТ СПИДОМЕТРА speed_120 =================
// Пользовательский шрифт с https://lvgl.io/tools/fontconverter.
// Файл speed_120.h лежит РЯДОМ со скетчем (в папке .ino).
// ВАЖНО: расширение должно быть .h, а не .c — Arduino IDE компилирует .c
// из папки скетча ОТДЕЛЬНЫМ блоком и не находит там "lvgl/lvgl.h", а .h
// сюда включается одним текстом с .ino — lv_conf.h менять не нужно.
// Имя шрифта внутри файла: const lv_font_t speed_120.
#ifdef LV_LVGL_H_INCLUDE_SIMPLE
#undef LV_LVGL_H_INCLUDE_SIMPLE
#endif
#define LV_LVGL_H_INCLUDE_SIMPLE 1   // в сгенерированном файле: #include "lvgl.h"
#include "speed_120.h"

// ================= ШРИФТЫ КИРИЛЛИЦЫ rus14 / rus24 =================
// Сгенерированы lv_font_conv 1.5.3 из Liberation Sans Bold (SIL OFL):
// печатный ASCII 0x20-0x7E, ° 0xB0, «—» 0x2014, Ё/ё и вся кириллица
// А-я 0x410-0x44F; 4 bpp, без сжатия — формат LVGL 8 (как у speed_120).
// Встроенный montserrat кириллицу НЕ содержит — поэтому ЛЮБОЙ текст
// 14/24 pt печатается этими шрифтами (см. fnt ниже), латиница в них
// тоже есть. Каждый шрифт лежит в своём namespace: внутренние static-имена
// файлов lv_font_conv (glyph_bitmap, glyph_dsc, cmaps, unicode_list,
// font_dsc, cache) СОВПАДАЮТ — без пространств имён включение двух и
// более таких .h в один .ino даёт «redefinition». using в конце каждого
// файла возвращает имя шрифта в глобал: пишем просто &rus14 / &rus24.
#ifdef LV_LVGL_H_INCLUDE_SIMPLE
#undef LV_LVGL_H_INCLUDE_SIMPLE
#endif
#define LV_LVGL_H_INCLUDE_SIMPLE 1
#include "rus14.h"
#ifdef LV_LVGL_H_INCLUDE_SIMPLE
#undef LV_LVGL_H_INCLUDE_SIMPLE
#endif
#define LV_LVGL_H_INCLUDE_SIMPLE 1
#include "rus24.h"

// ================= ШРИФТ 32 pt (имя/номер звонящего) =================
// Тот же Liberation Sans Bold (SIL OFL), 32 px, кириллица + ASCII + ° + «—»,
// 4 bpp, lv_font_conv 1.5.3, формат LVGL 8. Своя namespace-обёртка —
// как у rus14/rus24 (внутренние static-имена у файлов совпадают).
#ifdef LV_LVGL_H_INCLUDE_SIMPLE
#undef LV_LVGL_H_INCLUDE_SIMPLE
#endif
#define LV_LVGL_H_INCLUDE_SIMPLE 1
#include "rus32.h"

// ================= ПАРАМЕТРЫ МОТОРА И КОЛЕСА =================
constexpr int   MAGNETS        = 20;
constexpr int   POLE_PAIRS     = MAGNETS / 2;        // 10
constexpr int   FRONT_TEETH    = 11;
constexpr int   REAR_TEETH     = 68;
constexpr float GEAR_RATIO     = 68.0f / 11.0f;      // ~6.18
constexpr float WHEEL_CIRC_M   = 2.55f;              // м, 26" + 2x3.0
constexpr float MOTOR_RPM_MULT = 4.0f;

// ================= АКБ (для расчёта запаса хода) =================
// 13S Li-ion: полная 54.6 В; ёмкость 21 Ач (≈1.15 кВт·ч)
constexpr float BAT_AH   = 21.0f;
constexpr float BAT_VMAX = 54.6f;
constexpr float BAT_VMIN = 42.0f;   // ~3.23 В/банка — нижний порог

// ================= ДИСПЛЕЙ =================
#define TFT_SCK  18
#define TFT_MOSI 23
#define TFT_DC   14
#define TFT_CS   5
#define TFT_RST  4
#define BL_PIN   21
#define ROT      1

Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
Arduino_GFX *gfx = new Arduino_NV3007(
    bus, TFT_RST, 0, false, 142, 428, 12, 0, 14, 0,
    nv3007_279_init_operations, sizeof(nv3007_279_init_operations));

#define SW 428
#define SH 142

// ================= ВВОД (ЭНКОДЕР KY-040) =================
#define ENC_A   25
#define ENC_B   26
#define ENC_BTN 27
#define ENC_INVERT 0     // поставь 1, если направления вращения перепутаны

enum Ev : uint8_t { EV_NONE, EV_UP, EV_DOWN, EV_OK, EV_BACK, EV_NEXT, EV_RESET };

// Табличный квадратурный декодер: nibble = (пред.состояние << 2) | новое,
// состояние = (A << 1) | B. +1/-1 за каждый переход Грея; щелчок = 4 перехода.
static const int8_t ENC_TAB[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};
static uint8_t  encState = 0;      // два последних состояния (A,B)
static int16_t  encAcc   = 0;      // накопитель переходов
static uint32_t encLastStep = 0;   // антидребезг: не чаще 50 мс (ТЗ)
static bool     btnWas = false;    // кнопка нажата
static uint32_t btnT = 0;          // время нажатия кнопки
static uint32_t btnLast = 0;       // время последнего отпускания

Ev pollInput() {
  Ev e = EV_NONE;

  // ---- поворот ----
  uint8_t ab  = (uint8_t)(((digitalRead(ENC_A) ? 1 : 0) << 1) | (digitalRead(ENC_B) ? 1 : 0));
  uint8_t nib = (uint8_t)(((encState & 0x03) << 2) | ab);
  int8_t  d   = ENC_TAB[nib];
  encState    = (uint8_t)((encState << 2) | ab);
  if (d != 0) {
    encAcc += d;
    if (encAcc >= 4 || encAcc <= -4) {      // полный оборот на щелчок
      bool cw = (encAcc > 0);               // A опережает B = по часовой
#if ENC_INVERT
      cw = !cw;
#endif
      encAcc = 0;
      if (millis() - encLastStep >= 50) {  // антидребезг 50 мс (ТЗ)
        encLastStep = millis();
        // по ТЗ: по часовой = ВНИЗ/уменьшить, против часовой = ВВЕРХ/увеличить
        e = cw ? EV_DOWN : EV_UP;
        Serial.println(e == EV_UP ? "ENC: UP" : "ENC: DOWN");
      }
    }
  }

  // ---- кнопка: пороги срабатывают АВТОМАТИЧЕСКИ при удержании,
  // не дожидаясь отпускания: 2 c -> BACK («назад», на главный экран),
  // 5 c -> NEXT (вход в настройки), 10 c -> RESET (TRIP+VMAX+ODO).
  // Отпускание раньше 2 c -> OK (короткое нажатие). Каждый порог —
  // один раз за нажатие; при «перелёте» нескольких порогов за один опрос
  // срабатывает только старший. ----
  static bool fired2 = false, fired5 = false, fired10 = false;
  bool btn = (digitalRead(ENC_BTN) == LOW);
  if (btn && !btnWas && (millis() - btnLast) > 30) {   // фронт нажатия
    btnWas = true;
    btnT = millis();
    fired2 = fired5 = fired10 = false;
  }
  if (btn && btnWas && e == EV_NONE) {                 // удержание: пороги
    uint32_t dur = millis() - btnT;
    if      (!fired10 && dur >= 10000) { fired10 = fired5 = fired2 = true; e = EV_RESET; Serial.println("ENC: RESET (hold 10s): trip+vmax+odo"); }
    else if (!fired5  && dur >= 5000)  { fired5 = fired2 = true;           e = EV_NEXT;  Serial.println("ENC: NEXT (hold 5s): settings"); }
    else if (!fired2  && dur >= 2000)  { fired2 = true;                     e = EV_BACK;  Serial.println("ENC: BACK (hold 2s): main screen"); }
  }
  if (!btn && btnWas) {                                // отпускание
    btnWas = false;
    btnLast = millis();
    if (e == EV_NONE && !fired2 && !fired5 && !fired10) {   // держали < 2 c
      e = EV_OK;
      Serial.println("ENC: OK (short)");
    }
  }
  return e;
}

// ================= ПАЛИТРА =================
#define C_BG_D    0x000000
#define C_CARD_D  0x12161B
#define C_TXT_D   0xFFFFFF
#define C_DIM_D   0x8A9199
#define C_OFF_D   0x1C2126
#define C_BG_N    0xFFFFFF
#define C_CARD_N  0xE8E8E8
#define C_TXT_N   0x000000
#define C_DIM_N   0x555555
#define C_OFF_N   0xCCCCCC
#define C_GREEN   0x00E070
#define C_CYAN    0x22D3EE
#define C_AMBER   0xFFB020
#define C_ORNG    0xFF7043
#define C_RED     0xFF3B30
#define C_VIOL    0xB388FF

static uint32_t C_BG, C_CARD, C_TXT, C_DIM, C_OFF;

// ================= НАСТРОЙКИ (NVS) =================
struct Cfg {
  uint8_t bright   = 80;
  bool    mph      = false;
  float   wheel    = 2.55f;
  uint8_t poles    = 10;
  uint8_t motWarn  = 75;
  uint8_t socWarn  = 20;
  bool    night    = false;
  bool    ntfOn    = true;    // тост/звонок всплывают или нет
  char    fdMac[18] = "";     // привязка к контроллеру по MAC; "" = любой (АВТО)
} cfg;

static float odoKm = 0;
static float lastSavedOdo = 0;
Preferences prefs;

// запросы от BLE-задачи к главному циклу: NVS и LVGL трогаем только из loop()
static volatile bool nvsSaveReq  = false;   // сохранить cfg + trip в NVS
static volatile bool uiPaletteReq = false;   // применить палитру и перестроить экран
static volatile bool brightReq   = false;   // применить яркость (ledcWrite — только из loop)

void applyPalette() {
  if (cfg.night) {
    C_BG = C_BG_N; C_CARD = C_CARD_N; C_TXT = C_TXT_N; C_DIM = C_DIM_N; C_OFF = C_OFF_N;
  } else {
    C_BG = C_BG_D; C_CARD = C_CARD_D; C_TXT = C_TXT_D; C_DIM = C_DIM_D; C_OFF = C_OFF_D;
  }
}

void saveCfg() {
  prefs.begin("dash", false);
  prefs.putUChar("br", cfg.bright);
  prefs.putBool("mph", cfg.mph);
  prefs.putFloat("whl", cfg.wheel);
  prefs.putUChar("pol", cfg.poles);
  prefs.putUChar("mw", cfg.motWarn);
  prefs.putUChar("sw", cfg.socWarn);
  prefs.putBool("nt", cfg.night);
  prefs.putBool("non", cfg.ntfOn);
  prefs.putString("fmac", String(cfg.fdMac));     // привязка к контроллеру
  prefs.putFloat("odo", odoKm);
  prefs.end();
}

void loadCfg() {
  prefs.begin("dash", true);
  cfg.bright  = prefs.getUChar("br", 80);
  cfg.mph     = prefs.getBool("mph", false);
  cfg.wheel   = prefs.getFloat("whl", 2.55f);
  cfg.poles   = prefs.getUChar("pol", 10);
  cfg.motWarn = prefs.getUChar("mw", 75);
  cfg.socWarn = prefs.getUChar("sw", 20);
  cfg.night   = prefs.getBool("nt", false);
  cfg.ntfOn   = prefs.getBool("non", true);
  strlcpy(cfg.fdMac, prefs.getString("fmac", "").c_str(), sizeof cfg.fdMac);
  odoKm       = prefs.getFloat("odo", 0);
  prefs.end();
  applyPalette();
}

void setBrightness(uint8_t pct) {
  if (pct < 5) pct = 5;
  cfg.bright = pct;
  ledcWrite(BL_PIN, (255UL * pct) / 100);        // больше % = ярче (инверсия ШИМ убрана)
}

// ================= ТЕЛЕМЕТРИЯ =================
struct Tel {
  float speed = 0, volt = 0, curr = 0, power = 0, rpm = 0;
  int   soc = 0, motT = 0, ctlT = 0, gear = 0;
  bool  regen = false, brake = false, link = false;
  float trip = 0, tripSec = 0, avg = 0, vmax = 0, usedWh = 0, whkm = 0;
  float peakPwr = 0, peakCurr = 0, maxMotT = 0, maxCtlT = 0;
  float pEma = 0;                       // EMA мощности, ~12 c (для запаса хода)
} t;

// ---- энергонезависимое хранение пробега/пиков (NVS) ----
// Пробег, максимум, среднее, расход, пики и время поездки пишутся в NVS
// раз в минуту (и при сбросе/восстановлении), чтобы пережить снятие питания.
// Одометр odoKm сохраняется и здесь, и в saveCfg (при смене настроек).
static uint32_t lastTripSave = 0;
static bool     tripDirty    = false;

void saveTripData() {
  prefs.begin("dash", false);
  prefs.putFloat("trp", t.trip);
  prefs.putFloat("vmx", t.vmax);
  prefs.putFloat("avg", t.avg);
  prefs.putFloat("whk", t.whkm);
  prefs.putFloat("usw", t.usedWh);
  prefs.putFloat("ppw", t.peakPwr);
  prefs.putFloat("pcr", t.peakCurr);
  prefs.putFloat("mmt", t.maxMotT);
  prefs.putFloat("mct", t.maxCtlT);
  prefs.putFloat("tsc", t.tripSec);
  prefs.putFloat("odo", odoKm);
  prefs.end();
  lastSavedOdo = floor(odoKm);
  lastTripSave  = millis();
  tripDirty    = false;
}

void loadTripData() {
  prefs.begin("dash", true);
  t.trip     = prefs.getFloat("trp", 0);
  t.vmax     = prefs.getFloat("vmx", 0);
  t.avg      = prefs.getFloat("avg", 0);
  t.whkm     = prefs.getFloat("whk", 0);
  t.usedWh   = prefs.getFloat("usw", 0);
  t.peakPwr  = prefs.getFloat("ppw", 0);
  t.peakCurr = prefs.getFloat("pcr", 0);
  t.maxMotT  = prefs.getFloat("mmt", 0);
  t.maxCtlT  = prefs.getFloat("mct", 0);
  t.tripSec  = prefs.getFloat("tsc", 0);
  prefs.end();
  lastSavedOdo = floor(odoKm);
  lastTripSave = millis();
  tripDirty   = false;
  Serial.printf("[BOOT] trip restored: %.1f km, vmax %.0f, odo %.1f km\n",
                t.trip, t.vmax, odoKm);
}

// kind: 0 = пробег, 1 = максимум/пики, 2 = одометр, 3 = всё.
// Только меняет значения; сохранение — вызывающий (saveTripData/saveCfg).
static void resetTripKind(int kind) {
  if (kind == 0 || kind == 3) {
    t.trip = 0; t.tripSec = 0; t.avg = 0; t.whkm = 0; t.usedWh = 0;
  }
  if (kind == 1 || kind == 3) {
    t.vmax = 0; t.peakPwr = 0; t.peakCurr = 0; t.maxMotT = 0; t.maxCtlT = 0;
  }
  if (kind == 2 || kind == 3) {
    odoKm = 0; lastSavedOdo = 0;
  }
}

// ================= СЛОЙ FARDRIVER BLE =================
#define FD_SVC1 "0000ffe0-0000-1000-8000-00805f9b34fb"
#define FD_SVC2 "0000fff0-0000-1000-8000-00805f9b34fb"
static const char *FD_CHARS[4] = {
  "0000ffec-0000-1000-8000-00805f9b34fb",
  "0000ffe1-0000-1000-8000-00805f9b34fb",
  "0000ffe2-0000-1000-8000-00805f9b34fb",
  "0000ffe4-0000-1000-8000-00805f9b34fb",
};
#define FD_SCAN_EVERY  10000   // повтор поиска контроллера, мс
#define FD_PKT_TIMEOUT 4000    // нет пакетов 4 c -> реконнект (ТЗ)
#define FD_FIRST_WAIT  3000    // ждать первый валидный пакет после подписки

struct FdRaw {
  float volt = 0, curr = 0; int16_t rawRpm = 0;
  int gear = 0, motT = 0, ctlT = 0, soc = 0;
} fd;
static portMUX_TYPE fdMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t fdOk = 0, fdBad = 0, fdLastPkt = 0, fdLastTry = 0, fdLastLog = 0;
static NimBLEClient *fdClient = nullptr;
static NimBLERemoteCharacteristic *fdChr = nullptr;
static NimBLEAddress fdAddr;
static volatile bool fdConn = false;
static volatile bool fdBroken = false;   // BLE недоступен (init/клиент не создались)
static char fdMac[24] = "-";
static TaskHandle_t fdTaskH = nullptr;

// ---- привязка к контроллеру по MAC (два одинаковых мопеда) ----
// cfg.fdMac пусто -> АВТО: панель подключается к первому найденному Fardriver.
// cfg.fdMac заполнен -> подключается ТОЛЬКО к нему; остальные контроллеры
// в список выбора попадают, но соединение с ними не устанавливается.
#define FD_MAX_CAND 6
static char fdCandMac[FD_MAX_CAND][18];
static int8_t fdCandRssi[FD_MAX_CAND];
static uint8_t fdCandType[FD_MAX_CAND];
static volatile int fdCandCount = 0;
static portMUX_TYPE candMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool fdScanReq = false;      // запрос ручного сканирования из экрана выбора
static volatile bool fdRebindReq = false;    // сменить контроллер после выбора
static volatile uint32_t fdScanHoldUntil = 0; // не считать таймаут пакетов во время сканирования
static volatile uint32_t fdScanStartedAt = 0; // момент запуска ручного скана (для статуса UI)

// Соответствие номера кадра (pkt[1] & 0x3F) регистру контроллера
static const uint8_t fdTab[55] = {
  0xE2,0xE8,0xEE,0xE4,0x06,0x0C,0x12,0xE2,0xE8,0xEE,0x18,0x1E,0x24,0x2A,
  0xE2,0xE8,0xEE,0x30,0x5D,0x63,0x69,0xE2,0xE8,0xEE,0x7C,0x82,0x88,0x8E,
  0xE2,0xE8,0xEE,0x94,0x9A,0xA0,0xA6,0xE2,0xE8,0xEE,0xAC,0xB2,0xB8,0xBE,
  0xE2,0xE8,0xEE,0xC4,0xCA,0xD0,0xE2,0xE8,0xEE,0xD6,0xDC,0xF4,0xFA
};

// CRC-16 Modbus (seed 0x7F3C, poly 0xA001) по первым 14 байтам
static bool fdCrcOk(uint8_t *d, uint16_t len) {
  if (!d || len != 16) return false;
  uint16_t crc = 0x7F3C;
  for (int i = 0; i < 14; i++) {
    crc ^= d[i];
    for (int j = 0; j < 8; j++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc == ((d[15] << 8) | d[14]);
}

static void fdParse(uint8_t *pkt) {
  uint8_t id = pkt[1] & 0x3F;
  if (id >= sizeof(fdTab)) { fdBad++; return; }
  uint8_t *p = &pkt[2];
  portENTER_CRITICAL(&fdMux);
  switch (fdTab[id]) {
    case 0xE2:
      fd.gear   = ((p[0] >> 2) & 0b11) + 1;
      fd.rawRpm = (int16_t)((p[7] << 8) | p[6]);
      break;
    case 0xE8: {
      float v = ((p[1] << 8) | p[0]) / 10.0f;
      if (v >= 0 && v <= 130.0f) fd.volt = v;
      float c = (int16_t)((p[5] << 8) | p[4]) / 4.0f;
      if (c >= -200.0f && c <= 400.0f) fd.curr = c;
      break;
    }
    case 0xD6: { int x = (int16_t)((p[11] << 8) | p[10]); if (x > -30 && x < 150) fd.ctlT = x; break; }
    case 0xF4: { int x = (int16_t)((p[1] << 8) | p[0]); if (x > -30 && x < 250) fd.motT = x; fd.soc = p[3]; break; }
  }
  fdOk++;
  fdLastPkt = millis();
  portEXIT_CRITICAL(&fdMux);
}

static void fdOnNotify(NimBLERemoteCharacteristic *c, uint8_t *d, size_t len, bool isNotify) {
  (void)c; (void)isNotify;
  if (!fdCrcOk(d, (uint16_t)len)) { fdBad++; return; }   // + защита от nullptr/длины
  fdParse(d);
}

class FdCb : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient *c) override { fdConn = true; Serial.println("FD: connected"); }
  void onDisconnect(NimBLEClient *c, int reason) override {
    (void)c;
    fdConn = false;   // fdChr НЕ трогаем: указателем владеет задача fardriver
    Serial.printf("FD: disconnect, reason=%d\n", reason);
  }
};

// ---- вспомогательные функции привязки ----
// нормализация MAC: только hex-цифры и ':', буквы A-F в верхний регистр
static void macNorm(char *dst, size_t cap, const char *src) {
  size_t n = 0;
  if (!dst || cap == 0) return;
  for (; src && *src && n + 1 < cap; src++) {
    char c = *src;
    if (c >= 'a' && c <= 'f') c = (char)(c - 32);
    if (isxdigit((unsigned char)c) || c == ':') dst[n++] = c;
  }
  dst[n] = 0;
}

static bool fdMacEq(const char *a, const char *b) {
  char ma[18], mb[18];
  macNorm(ma, sizeof ma, a);
  macNorm(mb, sizeof mb, b);
  return !strcmp(ma, mb);
}

static bool fdIsController(const NimBLEAdvertisedDevice *d) {
  if (!d) return false;
  if (d->isAdvertisingService(NimBLEUUID(FD_SVC1)) ||
      d->isAdvertisingService(NimBLEUUID(FD_SVC2))) return true;
  String nm = String(d->getName().c_str());
  nm.toUpperCase();
  return nm.indexOf("FARDRIVER") >= 0 || nm.startsWith("FD");
}

static void fdCandClear() {
  portENTER_CRITICAL(&candMux);
  fdCandCount = 0;
  portEXIT_CRITICAL(&candMux);
}

static void fdCandAdd(const NimBLEAdvertisedDevice *d) {
  if (!d) return;
  char mac[18];
  macNorm(mac, sizeof mac, d->getAddress().toString().c_str());
  if (strlen(mac) != 17) return;
  int8_t rssi = d->getRSSI();
  uint8_t atype = d->getAddress().getType();
  portENTER_CRITICAL(&candMux);
  for (int i = 0; i < fdCandCount; i++) {
    if (!strcmp(fdCandMac[i], mac)) {
      fdCandRssi[i] = rssi;
      fdCandType[i] = atype;
      portEXIT_CRITICAL(&candMux);
      return;
    }
  }
  if (fdCandCount >= FD_MAX_CAND) { portEXIT_CRITICAL(&candMux); return; }
  strlcpy(fdCandMac[fdCandCount], mac, sizeof fdCandMac[0]);
  fdCandRssi[fdCandCount] = rssi;
  fdCandType[fdCandCount] = atype;
  fdCandCount++;
  portEXIT_CRITICAL(&candMux);
}

// Ручной скан для экрана выбора контроллера: собирает ВСЕ найденные
// Fardriver в список (до FD_MAX_CAND). Работает в задаче fardriver —
// интерфейс не замораживается. Скан 2.5 c; на это время снимаем таймаут
// пакетов, чтобы текущее соединение не реконнектилось.
static void fdScanCollect() {
  if (fdBroken || !fdClient) return;
  NimBLEScan *sc = NimBLEDevice::getScan();
  if (!sc) return;
  sc->setActiveScan(true);
  sc->setInterval(100);
  sc->setWindow(99);
  sc->clearResults();
  fdScanHoldUntil = millis() + 8000;   // скан 2.5 c + запас на таймаут 4 c
  fdScanStartedAt  = millis();
  Serial.println("FD: manual scan...");
  NimBLEScanResults res = sc->getResults(2500, false);
  int n = res.getCount();
  fdCandClear();
  for (int k = 0; k < n; k++) {
    const NimBLEAdvertisedDevice *d = res.getDevice(k);
    if (fdIsController(d)) fdCandAdd(d);
  }
  fdLastTry = millis();                       // не запускать второй скан сразу же
  Serial.printf("FD: manual scan: %d controller(s)\n", (int)fdCandCount);
}

// Работает в ЗАДАЧЕ FreeRTOS: блокирующий скан/коннект не морозит UI.
// При привязке подключается ТОЛЬКО к контроллеру с MAC == cfg.fdMac;
// без привязки — к первому найденному.
static bool fdTryConnect() {
  if (fdBroken || !fdClient) return false;
  NimBLEScan *sc = NimBLEDevice::getScan();
  if (!sc) return false;
  sc->setActiveScan(true);
  sc->setInterval(100);
  sc->setWindow(99);
  sc->clearResults();
  Serial.println("FD: scan...");
  NimBLEScanResults res = sc->getResults(2500, false);   // блокирующий скан 2.5 c
  int n = res.getCount();
  fdCandClear();
  for (int k = 0; k < n; k++) {
    const NimBLEAdvertisedDevice *d = res.getDevice(k);
    if (fdIsController(d)) fdCandAdd(d);
  }
  int target = -1;
  portENTER_CRITICAL(&candMux);
  if (cfg.fdMac[0]) {
    for (int i = 0; i < fdCandCount; i++)
      if (fdMacEq(cfg.fdMac, fdCandMac[i])) { target = i; break; }
  } else if (fdCandCount > 0) {
    target = 0;
  }
  portEXIT_CRITICAL(&candMux);
  if (target < 0) {
    Serial.println(cfg.fdMac[0] ? "FD: bound controller NOT found (wait for it)"
                               : "FD: not found");
    return false;
  }
  char mac[18];
  uint8_t atype = 0;
  portENTER_CRITICAL(&candMux);
  strlcpy(mac, fdCandMac[target], sizeof mac);
  atype = fdCandType[target];
  portEXIT_CRITICAL(&candMux);
  NimBLEAddress addr(std::string(mac), atype);
  if (!fdClient->connect(addr)) { Serial.println("FD: connect failed"); return false; }
  snprintf(fdMac, sizeof fdMac, "%s", mac);

  NimBLERemoteService *svc = fdClient->getService(FD_SVC1);
  if (!svc) svc = fdClient->getService(FD_SVC2);
  if (!svc) { Serial.println("FD: no service"); fdClient->disconnect(); return false; }
  fdChr = nullptr;
  for (uint8_t k = 0; k < 4 && !fdChr; k++) {
    NimBLERemoteCharacteristic *ch = svc->getCharacteristic(FD_CHARS[k]);
    if (ch && ch->canNotify()) fdChr = ch;
  }
  if (!fdChr) { Serial.println("FD: no notify characteristic"); fdClient->disconnect(); return false; }
  if (!fdChr->subscribe(true, fdOnNotify)) {
    Serial.println("FD: subscribe FAILED");
    fdClient->disconnect();
    return false;
  }

  // ждём первый валидный пакет: иначе подписка "глухая" -> реконнект
  uint32_t was = fdOk;
  for (uint32_t t0 = millis(); (millis() - t0) < FD_FIRST_WAIT && fdOk == was; ) delay(50);
  if (fdOk == was) {
    Serial.println("FD: no packets after subscribe -> retry");
    fdClient->disconnect();
    return false;
  }
  Serial.printf("FD: linked %s\n", fdMac);
  return true;
}

// Один проход обслуживания BLE (вызывается задачей; при неудаче создания
// задачи — главным циклом).
static void fdPollOnce() {
  if (fdBroken || !fdClient) return;
  uint32_t now = millis();

  // сменить контроллер после выбора в меню: разорвать текущую связь,
  // ниже задача сама найдёт привязанный MAC
  if (fdRebindReq) {
    fdRebindReq = false;
    if (fdClient->isConnected()) {
      Serial.println("FD: rebind -> disconnect");
      fdClient->disconnect();
    }
    fdConn = false;
    fdChr = nullptr;
    fdLastTry = millis() - FD_SCAN_EVERY + 1000;   // следующий поиск через ~1 c
  }

  // ручной скан из экрана выбора контроллера (работает и при связи)
  if (fdScanReq) {
    fdScanReq = false;
    fdScanCollect();
  }

  if (fdConn) {
    if (fdClient->isConnected()) {
      if (fdOk > 0 && now > fdScanHoldUntil &&
          now - fdLastPkt > FD_PKT_TIMEOUT) {              // таймаут пакетов
        Serial.println("FD: packet timeout -> reconnect");
        fdClient->disconnect();
      }
      if (now - fdLastLog > 2000) {
        fdLastLog = now;
        Serial.printf("FD ok=%u bad=%u age=%ums heap=%u\n",
                       (unsigned)fdOk, (unsigned)fdBad,
                       (unsigned)(now - fdLastPkt), (unsigned)ESP.getFreeHeap());
      }
    } else {
      fdConn = false;
      fdChr = nullptr;   // очистка только в задаче fardriver
    }
  } else if (now - fdLastTry >= FD_SCAN_EVERY) {
    fdLastTry = now;
    fdTryConnect();
  }
}

static void fdTaskFn(void *arg) {
  (void)arg;
  for (;;) {
    fdPollOnce();
    delay(100);
  }
}

// ================= BLE-СЕРВЕР УВЕДОМЛЕНИЙ =================
// Телефон (Android, companion-app) подключается ВТОРЫМ соединением:
// ESP32 остаётся central для Fardriver и одновременно peripheral для
// телефона. Протокол текстовый, UTF-8; каждая запись заканчивается '\n'.
#define NTF_SVC "c0de0001-7ac9-4c6b-9e31-5f1e2d3c4b5a"
#define NTF_IN  "c0de0002-7ac9-4c6b-9e31-5f1e2d3c4b5a"
#define NTF_CMD "c0de0003-7ac9-4c6b-9e31-5f1e2d3c4b5a"
#define NTF_MAX 8
#define NTF_LEN 512

struct NtfRec {
  char     who[32];
  char     text[180];    // 244 переполняли DRAM (+756 байт на 9 записей), раньше было 160
  char     num[24];
  char     app[8];       // тег приложения-источника (VK, SMS, GMA, ТЕЛ…)
  uint32_t wall;
  uint8_t  type;      // 0 = сообщение, 1 = звонок
};

static NtfRec ntfBuf[NTF_MAX];      // кольцо, пишет задача BLE
static NtfRec ntfSnap[NTF_MAX];     // снимок для UI (копия под спинлоком)
static volatile uint8_t  ntfHead = 0, ntfCount = 0;
static volatile uint32_t ntfSeq = 0;
static portMUX_TYPE ntfMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool     ntfCall = false;
static char             ntfCallWho[32];
static char             ntfCallNum[24];
static volatile uint32_t ntfCallMs = 0;
static volatile uint32_t ntfEpoch = 0, ntfEpochAt = 0;

static NimBLEServer        *ntfSrv = nullptr;
static NimBLECharacteristic *ntfCmd = nullptr;
static volatile int8_t      ntfBatt = -1;   // заряд телефона, %

// буфер накопителя записей (пишет только задача BLE)
static char     ntfAcc[NTF_LEN];
static uint16_t ntfAccLen = 0;

// копирование с очисткой управляющих символов и обрезкой по UTF-8
static void ntfCopy(char *dst, size_t cap, const char *src, size_t len) {
  if (!dst || cap == 0) return;
  size_t n = 0;
  for (size_t i = 0; i < len && n + 1 < cap; i++) {
    unsigned char c = (unsigned char)src[i];
    if (c < 0x20) c = ' ';
    dst[n++] = (char)c;
  }
  dst[n] = 0;
  // не оставлять «обрезанный» многобайтовый символ
  size_t lead = n;
  while (lead > 0 && ((unsigned char)dst[lead - 1] & 0xC0) == 0x80) lead--;
  if (lead > 0) {
    unsigned char b = (unsigned char)dst[lead - 1];
    size_t need = (b >= 0xF0) ? 4 : (b >= 0xE0) ? 3 : (b >= 0xC0) ? 2 : 1;
    if (n - (lead - 1) < need) n = lead - 1;
  }
  dst[n] = 0;
}

static uint32_t ntfNow() {
  if (!ntfEpoch) return 0;
  return ntfEpoch + (millis() - ntfEpochAt) / 1000;
}

static void ntfSetTime(uint32_t ep) {
  portENTER_CRITICAL(&ntfMux);
  ntfEpoch = ep;
  ntfEpochAt = millis();
  portEXIT_CRITICAL(&ntfMux);
}

static void ntfPush(uint8_t type, const char *who, size_t whoLen,
                    const char *text, size_t textLen,
                    const char *num, size_t numLen,
                    const char *app = "", size_t appLen = 0) {
  uint32_t wall = ntfNow();
  portENTER_CRITICAL(&ntfMux);
  NtfRec *m = &ntfBuf[ntfHead];
  ntfCopy(m->who, sizeof m->who, who, whoLen);
  ntfCopy(m->text, sizeof m->text, text, textLen);
  ntfCopy(m->num, sizeof m->num, num, numLen);
  ntfCopy(m->app, sizeof m->app, app, appLen);
  m->wall = wall;
  m->type = type;
  ntfHead = (ntfHead + 1) % NTF_MAX;
  if (ntfCount < NTF_MAX) ntfCount++;
  ntfSeq++;
  portEXIT_CRITICAL(&ntfMux);
}

static void ntfSetCall(bool on, const char *who, size_t whoLen,
                        const char *num, size_t numLen) {
  portENTER_CRITICAL(&ntfMux);
  ntfCall = on;
  if (on) {
    ntfCopy(ntfCallWho, sizeof ntfCallWho, who, whoLen);
    ntfCopy(ntfCallNum, sizeof ntfCallNum, num, numLen);
    ntfCallMs = millis();
  }
  portEXIT_CRITICAL(&ntfMux);
}

// ---- ответы панели телефону (NTF_CMD, notify) ----
// Все notify отправляются из loop(), а не из onWrite: NimBLE-колбэк и
// главный цикл не конфликтуют. Каждая строка — отдельная notify с '\n'.
static volatile bool    ntfStateReq = false;  // телефон попросил Q — отправить S/D/C
static volatile uint8_t ntfAckReq   = 0;      // 1=OK|S, 2=OK|D, 3=OK|Z, 4=OK|L

static void ntfSend(const char *line) {
  if (!line || !*line || !ntfCmd || !ntfSrv || ntfSrv->getConnectedCount() == 0) return;
  char b[224];
  size_t n = strlen(line);
  if (n > 200) n = 200;
  memcpy(b, line, n);
  b[n++] = '\n';
  // Дробим по 20 байт: даже если MTU остался 23 (согласование не удалось),
  // длинные S|/D| строки не обрежутся, а телефон соберёт их до '\n'.
  const size_t CH = 20;
  size_t off = 0;
  while (off < n) {
    size_t k = (n - off < CH) ? (n - off) : CH;
    ntfCmd->setValue((const uint8_t *)b + off, k);
    ntfCmd->notify();
    off += k;
  }
  Serial.printf("NTF -> %.*s\n", (int)(n - 1), line);
}

static bool paramFloat(const char *s, const char *key, float *out) {
  if (!s || !key || !out) return false;
  size_t kl = strlen(key);
  const char *p = s;
  while (*p) {
    const char *amp = strchr(p, '&');
    size_t len = amp ? (size_t)(amp - p) : strlen(p);
    if (len > kl && !strncmp(p, key, kl) && p[kl] == '=') {
      *out = strtof(p + kl + 1, nullptr);
      return true;
    }
    if (!amp) break;
    p = amp + 1;
  }
  return false;
}

// полное состояние панели: настройки + пробег/пики + привязка
static void ntfSendState() {
  char b[192];
  snprintf(b, sizeof b,
           "S|br=%u&mph=%d&whl=%.2f&pol=%u&mw=%u&sw=%u&night=%d&ntf=%d",
           (unsigned)cfg.bright, cfg.mph ? 1 : 0, cfg.wheel, (unsigned)cfg.poles,
           (unsigned)cfg.motWarn, (unsigned)cfg.socWarn,
           cfg.night ? 1 : 0, cfg.ntfOn ? 1 : 0);
  ntfSend(b);
  snprintf(b, sizeof b,
           "D|trip=%.2f&vmax=%.1f&odo=%.2f&avg=%.1f&whkm=%.2f&usedwh=%.1f"
           "&peakp=%.0f&peakc=%.1f&maxmot=%.0f&maxctl=%.0f&tripsec=%.0f",
           t.trip, t.vmax, odoKm, t.avg, t.whkm, t.usedWh,
           t.peakPwr, t.peakCurr, t.maxMotT, t.maxCtlT, t.tripSec);
  ntfSend(b);
  snprintf(b, sizeof b, "C|%s", cfg.fdMac[0] ? cfg.fdMac : "");
  ntfSend(b);
}

// одна запись (без '\n'), уже накопленная в ntfAcc
static void ntfLine(char *s) {
  if (!s || !*s) return;
  char t = s[0];
  if (s[1] == '|') {
    char *p1 = s + 2;
    char *p2 = strchr(p1, '|');
    size_t l1 = p2 ? (size_t)(p2 - p1) : strlen(p1);
    const char *p3 = p2 ? p2 + 1 : "";
    size_t l3 = strlen(p3);
    if (t == 'M') {
      ntfPush(0, l1 ? p1 : "Уведомление", l1 ? l1 : strlen("Уведомление"), p3, l3, "", 0);
    } else if (t == 'N') {            // N|тег|отправитель|текст
      const char *a = l1 ? p1 : "";
      char *p4 = strchr(p3, '|');
      size_t lwho = p4 ? (size_t)(p4 - p3) : strlen(p3);
      const char *txt = p4 ? p4 + 1 : "";
      ntfPush(0, lwho ? p3 : "Уведомление", lwho ? lwho : strlen("Уведомление"),
              txt, strlen(txt), "", 0, a, l1);
    } else if (t == 'C') {
      char cb[64];
      if (l3) snprintf(cb, sizeof cb, "Входящий: %s", p3);
      else    snprintf(cb, sizeof cb, "Входящий звонок");
      ntfPush(1, l1 ? p1 : "Звонок", l1 ? l1 : strlen("Звонок"),
              cb, strlen(cb), p3, l3, "ТЕЛ", 3);
      ntfSetCall(true, l1 ? p1 : "", l1, p3, l3);
    } else if (t == 'T') {
      uint32_t ep = (uint32_t)strtoul(p1, nullptr, 10);
      if (ep > 1600000000UL) ntfSetTime(ep);
    } else if (t == 'B') {              // заряд телефона
      int b = atoi(p1);
      if (b >= -1 && b <= 100) {
        portENTER_CRITICAL(&ntfMux);
        ntfBatt = (int8_t)b;
        portEXIT_CRITICAL(&ntfMux);
      }
    } else if (t == 'Z') {              // сброс: Z|trip / Z|max / Z|odo / Z|all
      int kind = !strcmp(p1, "trip") ? 0 : !strcmp(p1, "max") ? 1 :
                 !strcmp(p1, "odo")  ? 2 : !strcmp(p1, "all") ? 3 : -1;
      if (kind >= 0) {
        resetTripKind(kind);
        nvsSaveReq = true;
        ntfAckReq = 3;
        Serial.printf("NTF: reset %s (phone)\n", p1);
      }
    } else if (t == 'L') {              // привязка к контроллеру по MAC; L| = АВТО
      char mac[18];
      macNorm(mac, sizeof mac, p1);
      if (mac[0] && strlen(mac) != 17) {
        Serial.println("NTF: bad MAC ignored");
      } else {
        bool changed = strcmp(cfg.fdMac, mac) != 0;
        strlcpy(cfg.fdMac, mac, sizeof cfg.fdMac);
        nvsSaveReq = true;
        if (changed && fdConn && !fdMacEq(cfg.fdMac, fdMac)) fdRebindReq = true;
        ntfAckReq = 4;
        Serial.printf("NTF: bind MAC = %s\n", cfg.fdMac[0] ? cfg.fdMac : "AUTO");
      }
    } else if (t == 'S') {              // восстановление настроек: S|key=value&...
      float f;
      bool wasNight = cfg.night;
      if (paramFloat(p1, "br", &f))    cfg.bright  = (uint8_t)constrain((int)(f + 0.5f), 5, 100);
      if (paramFloat(p1, "mph", &f))   cfg.mph     = (f != 0.0f);
      if (paramFloat(p1, "whl", &f))   cfg.wheel   = constrain(f, 1.0f, 3.0f);
      if (paramFloat(p1, "pol", &f))   cfg.poles   = (uint8_t)constrain((int)(f + 0.5f), 4, 40);
      if (paramFloat(p1, "mw", &f))    cfg.motWarn = (uint8_t)constrain((int)(f + 0.5f), 60, 90);
      if (paramFloat(p1, "sw", &f))    cfg.socWarn = (uint8_t)constrain((int)(f + 0.5f), 10, 25);
      if (paramFloat(p1, "night", &f)) cfg.night   = (f != 0.0f);
      if (paramFloat(p1, "ntf", &f))   cfg.ntfOn   = (f != 0.0f);
      brightReq = true;
      if (cfg.night != wasNight) uiPaletteReq = true;
      nvsSaveReq = true;
      ntfAckReq = 1;
      Serial.println("NTF: settings restored (phone)");
    } else if (t == 'D') {              // восстановление пробега/пиков: D|key=value&...
      float f;
      if (paramFloat(p1, "trip", &f))    t.trip     = f > 0 ? f : 0;
      if (paramFloat(p1, "vmax", &f))    t.vmax     = f > 0 ? f : 0;
      if (paramFloat(p1, "odo", &f))   { odoKm      = f > 0 ? f : 0; lastSavedOdo = floor(odoKm); }
      if (paramFloat(p1, "avg", &f))     t.avg      = f > 0 ? f : 0;
      if (paramFloat(p1, "whkm", &f))    t.whkm     = f > 0 ? f : 0;
      if (paramFloat(p1, "usedwh", &f))  t.usedWh   = f > 0 ? f : 0;
      if (paramFloat(p1, "peakp", &f))   t.peakPwr  = f > 0 ? f : 0;
      if (paramFloat(p1, "peakc", &f))   t.peakCurr = f > 0 ? f : 0;
      if (paramFloat(p1, "maxmot", &f))  t.maxMotT  = f > 0 ? f : 0;
      if (paramFloat(p1, "maxctl", &f))  t.maxCtlT  = f > 0 ? f : 0;
      if (paramFloat(p1, "tripsec", &f)) t.tripSec  = f > 0 ? f : 0;
      tripDirty = false;
      nvsSaveReq = true;
      ntfAckReq = 2;
      Serial.println("NTF: trip data restored (phone)");
    }
  } else if (t == 'E') {
    ntfSetCall(false, nullptr, 0, nullptr, 0);
  } else if (t == 'X') {
    portENTER_CRITICAL(&ntfMux);
    ntfHead = 0;
    ntfCount = 0;
    ntfSeq++;
    portEXIT_CRITICAL(&ntfMux);
  } else if (t == 'Q') {               // телефон запрашивает состояние панели
    ntfStateReq = true;
  }
}

class NtfInCb : public NimBLECharacteristicCallbacks {
  uint8_t onWrite(NimBLECharacteristic *c, NimBLEAttValue &v, NimBLEConnInfo &ci) override {
    (void)c; (void)ci;
    const uint8_t *d = v.data();
    uint16_t n = v.size();
    if (!d) return 0;
    // если остался «хвост» от оборванной записи, а новая запись
    // начинается с нового типа — сбрасываем накопитель (не смешивать).
    if (ntfAccLen > 0 && n >= 2) {
      char c0 = (char)d[0];
      if ((c0 == 'M' || c0 == 'C' || c0 == 'T' || c0 == 'S' ||
           c0 == 'D' || c0 == 'Z' || c0 == 'L') && d[1] == '|') ntfAccLen = 0;
      else if ((c0 == 'E' || c0 == 'X' || c0 == 'Q') && d[1] == '\n') ntfAccLen = 0;
    }
    for (uint16_t i = 0; i < n; i++) {
      char ch = (char)d[i];
      if (ch == '\n') {
        ntfAcc[ntfAccLen] = 0;
        ntfLine(ntfAcc);
        ntfAccLen = 0;
      } else if (ch != '\r') {
        if (ntfAccLen < sizeof ntfAcc - 1) ntfAcc[ntfAccLen++] = ch;
        else ntfAccLen = 0;                 // переполнение — сбрасываем
      }
    }
    return 0;                               // 0 = успех
  }
};

static NtfInCb ntfInCb;

static bool phoneConnected() {
  return ntfSrv && ntfSrv->getConnectedCount() > 0;
}

static void ntfBegin() {
  if (!NimBLEDevice::setMTU(247))
    Serial.println("NTF: setMTU(247) FAILED (не критично)");
  ntfSrv = NimBLEDevice::createServer();
  if (!ntfSrv) { Serial.println("NTF: createServer FAILED"); return; }
  ntfSrv->advertiseOnDisconnect(true);
  NimBLEService *svc = ntfSrv->createService(NTF_SVC);
  if (!svc) { Serial.println("NTF: createService FAILED"); return; }
  NimBLECharacteristic *in = svc->createCharacteristic(
      NTF_IN, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR, NTF_LEN);
  if (!in) { Serial.println("NTF: createCharacteristic(NTF_IN) FAILED"); return; }
  in->setCallbacks(ntfInCb);
  ntfCmd = svc->createCharacteristic(
      NTF_CMD, NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ, 256);
  if (ntfCmd) ntfCmd->setValue((const uint8_t *)"", 0);
  if (!ntfSrv->start()) { Serial.println("NTF: server start FAILED"); return; }
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv) {
    adv->enableScanResponse(true);
    adv->setAdvertisingInterval(160);     // 100 мс — воздух для Fardriver
    adv->addServiceUUID(NTF_SVC);           // 128-бит UUID — в adv data
    adv->setName("EBIKE-DASH");            // имя — в scan response
    if (!adv->start()) Serial.println("NTF: advertising start FAILED");
  } else {
    Serial.println("NTF: getAdvertising() FAILED");
  }
  Serial.println("[BOOT] ntf service ok");
}

void fdBegin() {
  if (!NimBLEDevice::init("EBIKE-DASH")) {                // 2.x возвращает bool
    fdBroken = true;
    Serial.println("FD: NimBLE init FAILED (проверь совместимость версий ядра и NimBLE-Arduino!)");
    return;
  }
  fdClient = NimBLEDevice::createClient();
  if (!fdClient) {                                        // 
    fdBroken = true;
    Serial.println("FD: createClient FAILED");
  } else {
    static FdCb fdCb;
    fdClient->setCallbacks(fdCb);   // master-ветка NimBLE — setCallbacks(ССЫЛКА);
                                    // релизы 1.4.x-2.6.0: setClientCallbacks(&fdCb)
    fdLastTry = millis() - FD_SCAN_EVERY + 1500;   // первый поиск через ~1.5 c
  }
  ntfBegin();                                             // сервер уведомлений + реклама
  if (fdClient) {
    if (xTaskCreatePinnedToCore(fdTaskFn, "fardriver", 8192, nullptr, 1, &fdTaskH, 0) != pdPASS) {
      fdTaskH = nullptr;
      Serial.println("FD: task create FAILED -> BLE в главном цикле");
    }
  }
  Serial.println("[BOOT] ble ok");
}

bool fdLinked() { return !fdBroken && fdConn && fdOk > 0 && (millis() - fdLastPkt < FD_PKT_TIMEOUT); }

// ================= ПРИЁМ ДАННЫХ В UI =================
static float lastSpeed = 0;

static void integrate(float dt) {
  t.trip    += t.speed * dt / 3600.0f;
  t.tripSec += dt;
  if (t.speed > t.vmax) t.vmax = t.speed;
  if (t.power > 0) t.usedWh += t.power * dt / 3600.0f;
  if (t.tripSec > 60) t.avg = t.trip / (t.tripSec / 3600.0f);
  if (t.trip > 0.2f) t.whkm = t.usedWh / t.trip;
  if (fabs(t.power) > t.peakPwr) t.peakPwr = fabs(t.power);
  if (fabs(t.curr) > t.peakCurr) t.peakCurr = fabs(t.curr);
  if (t.motT > t.maxMotT) t.maxMotT = t.motT;
  if (t.ctlT > t.maxCtlT) t.maxCtlT = t.ctlT;
  t.pEma += (t.power - t.pEma) * (dt / 12.0f);   // EMA мгновенной мощности
  tripDirty = true;                               // сохранить в NVS раз в минуту
}

static void syncData(float dt) {
  t.link = fdLinked();
  if (t.link) {
    FdRaw c;
    portENTER_CRITICAL(&fdMux); c = fd; portEXIT_CRITICAL(&fdMux);
    t.volt = c.volt; t.curr = c.curr; t.soc = c.soc;
    t.motT = c.motT; t.ctlT = c.ctlT; t.gear = c.gear;
    int16_t rr = c.rawRpm < 0 ? 0 : c.rawRpm;
    float motorRpm = rr * MOTOR_RPM_MULT / cfg.poles;
    float wheelRpm = motorRpm / GEAR_RATIO;
    t.speed = (wheelRpm * cfg.wheel * 60.0f) / 1000.0f;
    t.rpm   = motorRpm;
    t.power = t.volt * t.curr;
    t.regen = t.curr < -0.5f;

    float acc = (t.speed - lastSpeed) / dt;
    t.brake = (t.curr < -1.0f) || (acc < -2.0f);
    lastSpeed = t.speed;

    odoKm += t.speed * dt / 3600.0f;
    if (odoKm - lastSavedOdo >= 1.0f) {          // автосохранение ODO (ТЗ)
      saveCfg();
      lastSavedOdo = floor(odoKm);
      Serial.printf("ODO saved: %.1f km\n", odoKm);
    }
    integrate(dt);
  } else {
    // ЖЁСТКОЕ ОТКЛЮЧЕНИЕ ДЕМО: без связи — нули и NO LINK
    t.speed = t.volt = t.curr = t.power = t.rpm = 0;
    t.soc = t.motT = t.ctlT = t.gear = 0;
    t.regen = t.brake = false;
    t.pEma = 0;
    lastSpeed = 0;
  }
}

// ================= LVGL UI =================
static lv_disp_draw_buf_t dbuf;
static lv_color_t buf[SW * 16];
#define NSCR 6
enum { SCR_RIDE, SCR_SET, SCR_DATA, SCR_LINK, SCR_MSG, SCR_CTRL };
static lv_obj_t *scr[NSCR];
static int cur = SCR_RIDE;

// RIDE: seg — полоса заряда АКБ из 30 «квадратиков» (верх экрана)
static lv_obj_t *seg[30];
static lv_obj_t *rSpeed, *rBt, *rSoc;              // центр и верхняя строка
static lv_obj_t *rMot, *rCtl, *rRange;            // левая колонка MOT/CTL/RANGE
static lv_obj_t *rBattIc, *rVolt, *rPwr, *rCur;   // нижняя полоса (значок + V/W/A)
static lv_obj_t *bar[3];                           // плитки нижней полосы
static lv_obj_t *rTrip, *rOdo, *rVmax;             // правая колонка
static lv_obj_t *gMode;                            // ОДНА надпись режима
static lv_obj_t *iV[12];                           // 12 плиток DATA
static lv_obj_t *sRow[12], *sVal[12], *setList;   // 12 строк (добавлен КОНТРОЛЛЕР)
static int sHl = 0, sEdit = -1;
static bool resetConfirm = false;
static int resetTarget = -1;
static lv_obj_t *lV[9];

// экран выбора контроллера (привязка по MAC)
static lv_obj_t *ctrlStatus = nullptr;
static lv_obj_t *ctrlBox[3] = {nullptr, nullptr, nullptr};
static lv_obj_t *ctrlRow[3]  = {nullptr, nullptr, nullptr};
static int ctrlSel = 0, ctrlTop = 0;

// экран СООБЩЕНИЯ, тост-уведомление и оверлей звонка
static lv_obj_t *msgList = nullptr, *msgHdrStatus = nullptr, *msgEmpty = nullptr;
static lv_obj_t *msgClock = nullptr;               // часы в шапке
static char     msgClockBuf[8] = "";               // кэш строки часов
static uint32_t msgBuiltSeq = 0;
static lv_obj_t *toast = nullptr;
static uint32_t toastUntil = 0;
static uint32_t toastSeq = 0;
static bool toastActive = false;
static lv_obj_t *callOv = nullptr;
static uint8_t snapCount = 0, snapHead = 0;

static void my_flush(lv_disp_drv_t *d, const lv_area_t *a, lv_color_t *c) {
  gfx->draw16bitRGBBitmap(a->x1, a->y1, (uint16_t *)&c->full,
                          a->x2 - a->x1 + 1, a->y2 - a->y1 + 1);
  lv_disp_flush_ready(d);
}

// текст 14/24 pt — РУССКИЕ шрифты rus14/rus24 (кириллица +
// ASCII + ° + «—»); встроенный montserrat кириллицы НЕ содержит. Значок
// АКБ — исключение: глиф LV_SYMBOL_BATTERY_FULL есть только во
// встроенном montserrat_24 (шрифт ставится ему явно, см. rBattIc).
static const lv_font_t *fnt(int s) {
#if LV_FONT_MONTSERRAT_48              // 48 больше не обязателен
  if (s >= 48) return &lv_font_montserrat_48;
#endif
  if (s >= 32) return &rus32;           // 32 pt: имя/номер звонящего
  if (s >= 24) return &rus24;           // русский шрифт 24 pt
  return &rus14;                        // русский шрифт 14 pt
}

static bool lvOom = false;   // пул LVGL исчерпан при построении

static lv_obj_t *lbl(lv_obj_t *p, const char *s, int size, uint32_t col,
                     int x, int y, lv_align_t al = LV_ALIGN_TOP_LEFT) {
  if (lvOom || !p) return nullptr;              // NULL-безопасность
  lv_obj_t *o = lv_label_create(p);
  if (!o) { lvOom = true; return nullptr; }     // 
  lv_label_set_text(o, s);
  lv_obj_set_style_text_font(o, fnt(size), 0);
  lv_obj_set_style_text_color(o, lv_color_hex(col), 0);
  lv_obj_align(o, al, x, y);
  return o;
}

// смена текста с ПЕРЕВЫРАВНИВАНИЕМ. lv_obj_align() в LVGL 8.3
// разовый: без повторного выравнивания растущая подпись уезжает вправо
// (скорость теряла центр, правые TRIP/VMAX/ODO — правый край).
static void relabel(lv_obj_t *o, const char *txt, lv_align_t al, int x, int y) {
  if (!o) return;
  lv_label_set_text(o, txt);
  lv_obj_align(o, al, x, y);
}

static lv_obj_t *box(lv_obj_t *p, int x, int y, int w, int h, uint32_t bg, int r) {
  if (lvOom || !p) return nullptr;              // 
  lv_obj_t *o = lv_obj_create(p);
  if (!o) { lvOom = true; return nullptr; }     // 
  lv_obj_set_pos(o, x, y); lv_obj_set_size(o, w, h);
  lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
  lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(o, 0, 0);
  lv_obj_set_style_radius(o, r, 0);
  lv_obj_set_style_pad_all(o, 0, 0);
  lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
  return o;
}

static lv_obj_t *newscr(int i) {
  lv_obj_t *s = lv_obj_create(NULL);
  if (!s) { lvOom = true; return nullptr; }     // 
  lv_obj_set_style_bg_color(s, lv_color_hex(C_BG), 0);
  lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
  lv_obj_set_style_pad_all(s, 0, 0);
  lv_obj_set_style_border_width(s, 0, 0);
  lv_obj_set_style_radius(s, 0, 0);
  lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);
  // заголовков-подписей внизу нет ни на одном экране ( убрала
  // RIDE, — SETTINGS, — DATA). На LINK внизу — статус BLE, не заголовок.
  // 4 точки-индикатора экранов убраны со всех экранов
  return s;
}

// при исчерпании пула LVGL сносим недостроенный экран целиком
// (атомарная сборка) — вместо падения StoreProhibited на NULL-объекте.
static void buildFail(int i) {
  Serial.println("LVGL: OUT OF MEMORY — экран не построен! Увеличь LV_MEM_SIZE в lv_conf.h");
  if (scr[i]) lv_obj_del(scr[i]);
  scr[i] = nullptr;
  lvOom = false;
}

// ---------- Экран 1: RIDE (главный) ----------
// Верх: полоса из 30 «квадратиков» во всю ширину — заряд АКБ 0-100%
// (цвет по уровню: зелёный -> жёлтый -> оранжевый -> красный); под ней
// строка статуса: связь (слева), ОДНА надпись активного режима ЭКО /
// ДРАЙВ / ПАУЭР его цветом, SOC % (справа).
// Центр — скорость,
// только цифры (speed_120). Слева — температуры MOT/CTL и RANGE (
// ), справа — TRIP/VMAX/ODO, колонки симметричны (строки 34/60/86).
// Внизу — полоса из трёх плиток: [значок АКБ + вольты] |
// ватты | амперы. W и A — буквами, «V» заменена значком аккумулятора.
static void buildRide() {
  lv_obj_t *s = newscr(SCR_RIDE); scr[SCR_RIDE] = s;
  if (!s) return;                                // 

  // полоса заряда: 30 квадратиков 12x12, x от 4 до 422
  for (int i = 0; i < 30; i++) seg[i] = box(s, 4 + i * 14, 1, 12, 12, C_OFF, 2);

  // строка статуса под полосой: связь (слева) и процент заряда (справа)
  rBt  = lbl(s, "ПОИСК", 14, C_DIM, 6, 16);
  rSoc = lbl(s, "--%", 14, C_DIM, -6, 16, LV_ALIGN_TOP_RIGHT);
  // вместо ТРЁХ надписей ECO/DRIVE/POWER — ОДНА, 24 pt:
  // показывается только текущий режим, цветом режима (в updateUI)
  gMode = lbl(s, "---", 24, C_DIM, 60, 12);

  // спидометр — цифры шрифтом speed_120 (120 пкс в конвертере,
  // ~85-95 пкс высотой цифр). Двухзначное число ~120 пкс ширины — между
  // колонками (левая до x~140, правая от x=282); трёхзначное может
  // подходить к правой колонке — тогда уменьшите кегль в конвертере.
  // Цвет — всегда основной текст, перевыравнивание по центру
  // после каждой смены текста — в updateUI (relabel).
  rSpeed = lv_label_create(s);
  if (rSpeed) {
    lv_label_set_text(rSpeed, "0");
    lv_obj_set_style_text_font(rSpeed, &speed_120, 0);
    lv_obj_set_style_text_color(rSpeed, lv_color_hex(C_TXT), 0);
    lv_obj_align(rSpeed, LV_ALIGN_CENTER, 0, 1);   // центр y=72
  }

  // левая колонка — температура мотора (MOT) и контроллера
  // (CTL) — красные при перегреве (цвет в updateUI), ниже — RANGE.
  // Значения — к общему правому краю x=140, строки 34/60/86, симметрично
  // правой колонке. Цифры скорости начинаются от x~151 — не задеваются.
  lbl(s, "МОТОР", 14, C_DIM, 6, 34);
  rMot   = lbl(s, "--", 24, C_TXT, -(SW - 140), 34, LV_ALIGN_TOP_RIGHT);
  lbl(s, "КОНТР", 14, C_DIM, 6, 60);
  rCtl   = lbl(s, "--", 24, C_TXT, -(SW - 140), 60, LV_ALIGN_TOP_RIGHT);
  lbl(s, "ЗАПАС", 14, C_DIM, 6, 86);
  rRange = lbl(s, "--", 24, C_VIOL, -(SW - 140), 86, LV_ALIGN_TOP_RIGHT);

  // НИЖНЯЯ полоса из трёх плиток — вольты/ватты/амперы
  // «подальше от спидометра»: [значок АКБ + значение] | ватты | амперы.
  // Значок LV_SYMBOL_BATTERY_FULL есть во встроенном montserrat_24;
  // цвет значка — по уровню заряда (updateUI). W и A — буквами.
  for (int i = 0; i < 3; i++) bar[i] = box(s, 4 + i * 142, 114, 136, 26, C_CARD, 6);
  rBattIc = lbl(bar[0], LV_SYMBOL_BATTERY_FULL, 24, C_GREEN, 8, 0, LV_ALIGN_LEFT_MID);
  if (rBattIc) lv_obj_set_style_text_font(rBattIc, &lv_font_montserrat_24, 0);  // глиф АКБ есть ТОЛЬКО во встроенном montserrat_24
  rVolt   = lbl(bar[0], "--", 24, C_TXT, -6, 0, LV_ALIGN_RIGHT_MID);
  rPwr    = lbl(bar[1], "0 Вт", 24, C_AMBER, 0, 0, LV_ALIGN_CENTER);
  rCur    = lbl(bar[2], "0 А", 24, C_CYAN, 0, 0, LV_ALIGN_CENTER);

  // правая колонка — TRIP, под ним VMAX, ниже ODO (: строки 34/60/86,
  // симметрично левой; TRIP больше не задевает надпись SOC % сверху)
  lbl(s, "ПРОБЕГ", 14, C_DIM, 282, 34);
  rTrip = lbl(s, "0.0 км", 24, C_CYAN, -8, 34, LV_ALIGN_TOP_RIGHT);
  lbl(s, "МАКС", 14, C_DIM, 282, 60);
  rVmax = lbl(s, "0 км/ч", 24, C_AMBER, -8, 60, LV_ALIGN_TOP_RIGHT);
  lbl(s, "ВСЕГО", 14, C_DIM, 282, 86);
  rOdo  = lbl(s, "0 км", 24, C_TXT, -8, 86, LV_ALIGN_TOP_RIGHT);

  if (lvOom) buildFail(SCR_RIDE);                // атомарная сборка
}

// ---------- Экран 2: SETTINGS (прокручиваемый список, 14 pt) ----------
static const char *SN[12] = {"ЯРКОСТЬ", "ЕДИНИЦЫ", "ОКРУЖНОСТЬ КОЛЕСА", "ПАРЫ ПОЛЮСОВ",
                            "ПОРОГ Т МОТ", "ПОРОГ ЗАРЯДА", "ДЕНЬ/НОЧЬ",
                            "УВЕДОМЛЕНИЯ", "КОНТРОЛЛЕР",
                            "СБРОС ПРОБЕГА", "СБРОС МАКС", "СБРОС ОДОМЕТРА"};

static void fmtSet(int i, char *b, size_t n) {
  switch (i) {
    case 0: snprintf(b, n, "%d%%", cfg.bright); break;
    case 1: snprintf(b, n, "%s", cfg.mph ? "миль/ч" : "км/ч"); break;
    case 2: snprintf(b, n, "%.2f м", cfg.wheel); break;
    case 3: snprintf(b, n, "%d", cfg.poles); break;
    case 4: snprintf(b, n, "%d°C", cfg.motWarn); break;
    case 5: snprintf(b, n, "%d%%", cfg.socWarn); break;
    case 6: snprintf(b, n, "%s", cfg.night ? "НОЧЬ" : "ДЕНЬ"); break;
    case 7: snprintf(b, n, "%s", cfg.ntfOn ? "ВКЛ" : "ВЫКЛ"); break;
    case 8: snprintf(b, n, "%s", cfg.fdMac[0] ? cfg.fdMac : "АВТО"); break;
    case 9:
    case 10:
    case 11: snprintf(b, n, "%s", resetConfirm ? "ТОЧНО?" : "НАЖМИ ОК"); break;
  }
}

static void buildSet() {
  lv_obj_t *s = newscr(SCR_SET); scr[SCR_SET] = s;
  if (!s) return;                                // 

  // Контейнер с прокруткой: 10 строк по 20 px = 200 px контента
  setList = lv_obj_create(s);
  if (!setList) lvOom = true;                    // 
  else {
    lv_obj_set_pos(setList, 0, 0);
    lv_obj_set_size(setList, SW, SH);              // вся высота экрана
    lv_obj_set_style_bg_color(setList, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(setList, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(setList, 0, 0);
    lv_obj_set_style_pad_all(setList, 0, 0);
    lv_obj_set_style_radius(setList, 0, 0);
  }

  for (int i = 0; i < 12; i++) {              // 12 строк (в т.ч. КОНТРОЛЛЕР)
    sRow[i] = box(setList, 8, i * 20, SW - 16, 18, C_CARD, 3);
    lbl(sRow[i], SN[i], 14, C_DIM, 6, 0, LV_ALIGN_LEFT_MID);
    char b[24]; fmtSet(i, b, sizeof b);
    sVal[i] = lbl(sRow[i], b, 14, C_TXT, -6, 0, LV_ALIGN_RIGHT_MID);
  }
  if (lvOom) buildFail(SCR_SET);                 // атомарная сборка
}

static void setRefresh() {
  if (cur != SCR_SET) return;      // страховка — не трогаем объекты,
                                   // если экран настроек удалён
  for (int i = 0; i < 12; i++) {
    char b[24]; fmtSet(i, b, sizeof b);
    lv_label_set_text(sVal[i], b);
    lv_obj_align(sVal[i], LV_ALIGN_RIGHT_MID, -6, 0);   // правый край
    lv_obj_set_style_bg_color(sRow[i], lv_color_hex(i == sHl ? 0x0E2A33 : C_CARD), 0);
    lv_obj_set_style_text_color(sVal[i], lv_color_hex(i == sHl ? (sEdit == i ? C_AMBER : C_CYAN) : C_TXT), 0);
  }
  if (sRow[sHl]) lv_obj_scroll_to_view(sRow[sHl], LV_ANIM_ON);
}

static void rebuildAllScreens();   // объявление до использования

static void setStep(int i, int dir) {
  switch (i) {
    case 0: setBrightness(constrain(cfg.bright + dir * 10, 10, 100)); break;
    case 1: cfg.mph = !cfg.mph; break;
    case 2: cfg.wheel = constrain(cfg.wheel + dir * 0.05f, 1.0f, 3.0f); break;
    case 3: cfg.poles = constrain(cfg.poles + dir * 2, 4, 40); break;
    case 4: cfg.motWarn = constrain(cfg.motWarn + dir * 10, 60, 90); break;  // 60/70/80/90
    case 5: cfg.socWarn = constrain(cfg.socWarn + dir * 5, 10, 25); break;   // 10/15/20/25
    case 6: cfg.night = !cfg.night; applyPalette(); rebuildAllScreens(); break;
    case 7: cfg.ntfOn = !cfg.ntfOn; break;    // тост/звонок вкл-выкл
  }
}

// ---------- Экран 3: DATA (12 плиток 3x4 на весь экран) ----------
static void buildData() {
  lv_obj_t *s = newscr(SCR_DATA); scr[SCR_DATA] = s;
  if (!s) return;                                // 
  // сетка 3x4 на весь экран (высота плитки 25 -> 33,
  // строки 2/37/72/107) — место, освободившееся после удаления
  // заголовка «DATA», занято двумя новыми плитками GEAR и SOC
  const char *nm[12] = {"ПРОБЕГ", "ВРЕМЯ", "СРЕДН СК", "МАКС", "ВСЕГО", "РАСХОД",
                        "ПИК МОЩ", "ПИК ТОК", "МАКС МОТ", "МАКС КОНТР",
                        "РЕЖИМ", "ЗАРЯД"};
  const uint32_t cl[12] = {C_CYAN, C_AMBER, C_GREEN, C_RED, C_TXT, C_VIOL,
                            C_AMBER, C_CYAN, C_RED, C_RED, C_GREEN, C_CYAN};
  for (int i = 0; i < 12; i++) {
    int x = 6 + (i % 3) * 141, y = 2 + (i / 3) * 35;
    lv_obj_t *tile = box(s, x, y, 133, 33, C_CARD, 4);
    lbl(tile, nm[i], 14, C_DIM, 6, 0, LV_ALIGN_LEFT_MID);          // имя — в плитке
    iV[i] = lbl(tile, "-", 14, cl[i], -6, 0, LV_ALIGN_RIGHT_MID);  // значение — в плитке
  }
  if (lvOom) buildFail(SCR_DATA);               // атомарная сборка
}

// ---------- Экран 4: LINK (диагностика BLE) ----------
static void buildLink() {
  lv_obj_t *s = newscr(SCR_LINK); scr[SCR_LINK] = s;
  if (!s) return;                                // 
  const char *nm[8] = {"СОСТОЯНИЕ BLE", "ПАКЕТЫ ОК", "ОШИБКИ CRC", "ПОСЛ. ПАКЕТ",
                       "RSSI", "MAC-АДРЕС", "ИСТОЧНИК", "МОТОР/КОНТР"};
  for (int i = 0; i < 8; i++) {
    int x = (i < 4) ? 6 : 218, y = (i % 4) * 27;
    lv_obj_t *tb = box(s, x, y, 208, 25, C_CARD, 4);
    lbl(tb, nm[i], 14, C_DIM, 6, 0, LV_ALIGN_LEFT_MID);
    lV[i] = lbl(tb, "-", 14, C_TXT, -6, 0, LV_ALIGN_RIGHT_MID);
  }
  lV[8] = lbl(s, "НЕТ СВЯЗИ", 14, C_AMBER, 8, 112);   // на месте заголовка
  if (lvOom) buildFail(SCR_LINK);                // атомарная сборка
}

// ---------- Экран 5: СООБЩЕНИЯ ----------
// Список последних 8 записей: отправитель + время + первая строка текста.
// Прокрутка — энкодером; OK — назад на главный; BACK (2 c) — тоже главный.
static void ntfSnapshot() {
  portENTER_CRITICAL(&ntfMux);
  snapCount = ntfCount;
  snapHead  = ntfHead;
  memcpy(ntfSnap, ntfBuf, sizeof ntfBuf);
  portEXIT_CRITICAL(&ntfMux);
}

static void msgFmtTime(uint32_t wall, char *o, int n) {
  if (!wall) { snprintf(o, n, "--:--"); return; }
  time_t tt = (time_t)wall;
  struct tm tmv;
  gmtime_r(&tt, &tmv);
  snprintf(o, n, "%02d:%02d", tmv.tm_hour, tmv.tm_min);
}

// цвет чипа-значка по тегу приложения. Известные — в
// узнаваемых цветах, прочие — стабильный цвет из букв (одинаков каждый раз).
static uint32_t tagColor(const char *a) {
  if (!a || !a[0]) return C_CYAN;
  if (!strcmp(a, "VK"))  return 0x5B8DEF;   // синий VK
  if (!strcmp(a, "GMA")) return 0xE0523B;   // красный Gmail
  if (!strcmp(a, "SMS")) return C_GREEN;
  if (!strcmp(a, "TG"))  return 0x2AABEE;   // голубой Telegram
  if (!strcmp(a, "WA"))  return 0x25C05A;   // зелёный WhatsApp
  if (!strcmp(a, "VB"))  return C_VIOL;     // фиолетовый Viber
  if (!strcmp(a, "ML"))  return C_ORNG;     // прочая почта
  if (!strcmp(a, "ТЕЛ")) return C_AMBER;    // телефон
  uint8_t h = 0;
  for (const char *q = a; *q; q++) h = (uint8_t)(h * 13 + (unsigned char)*q);
  static const uint32_t pal[4] = {0x5B8DEF, 0x25C05A, C_AMBER, C_VIOL};
  return pal[h & 3];
}

// чип-значок приложения — цветная плашка с тегом (до 4 симв.)
// внутри карточки/тоста. Возвращает ширину или 0 (тег пуст/память кончилась).
static int tagChip(lv_obj_t *p, int x, int y, const char *tag) {
  if (lvOom || !p || !tag || !tag[0]) return 0;
  int len = 0; while (tag[len] && len < 4) len++;
  int w = 14 + 8 * len;
  lv_obj_t *c = box(p, x, y, w, 22, tagColor(tag), 4);
  if (!c) return 0;
  char b[8]; memcpy(b, tag, len); b[len] = 0;
  lbl(c, b, 14, 0x101418, 0, -3, LV_ALIGN_CENTER);
  return w;
}

static void msgRebuild() {
  if (!msgList) return;
  uint32_t seq = ntfSeq;                          // если придёт новое — пересоберём
  lv_obj_clean(msgList);
  msgEmpty = nullptr;
  ntfSnapshot();
  uint8_t cnt = snapCount, head = snapHead;
  // карточки выше (54 пкс), текст — в ДВЕ строки с переносом;
  // слева чип-значок приложения, имя правее; без тега — полоска
  for (uint8_t k = 0; k < cnt; k++) {
    uint8_t idx = (uint8_t)((head + NTF_MAX - 1 - k) % NTF_MAX);
    NtfRec &m = ntfSnap[idx];
    lv_obj_t *card = box(msgList, 8, k * 56, 412, 54, C_CARD, 4);
    if (!card) break;
    char tb[8]; msgFmtTime(m.wall, tb, sizeof tb);
    int chipW = m.app[0] ? tagChip(card, 6, 4, m.app) : 0;
    if (!chipW) box(card, 0, 0, 4, 54, m.type ? C_AMBER : C_CYAN, 0);
    int wx = chipW ? 6 + chipW + 8 : 8;
    lv_obj_t *w = lbl(card, m.who, 14, m.type ? C_AMBER : C_CYAN, wx, 2);
    if (w) { lv_obj_set_width(w, chipW ? 250 : 300); lv_label_set_long_mode(w, LV_LABEL_LONG_DOT); }
    lbl(card, tb, 14, C_DIM, -8, 2, LV_ALIGN_TOP_RIGHT);
    lv_obj_t *tx = lbl(card, m.text, 14, C_TXT, 8, 19);
    if (tx) { lv_obj_set_width(tx, 396); lv_label_set_long_mode(tx, LV_LABEL_LONG_WRAP); }
  }
  if (!cnt) msgEmpty = lbl(msgList, "НЕТ УВЕДОМЛЕНИЙ", 14, C_DIM, 0, 0, LV_ALIGN_CENTER);
  lv_obj_scroll_to_y(msgList, 0, LV_ANIM_OFF);
  msgBuiltSeq = seq;
}

static void msgRefresh() {
  if (msgClock) {                                   // часы по центру шапки
    char cb[8]; msgFmtTime(ntfNow(), cb, sizeof cb);
    if (strcmp(cb, msgClockBuf)) {
      strcpy(msgClockBuf, cb);
      lv_label_set_text(msgClock, cb);
      lv_obj_align(msgClock, LV_ALIGN_TOP_MID, 0, 0);
    }
  }
  if (msgHdrStatus) {
    bool pc = phoneConnected();
    int8_t batt;
    portENTER_CRITICAL(&ntfMux); batt = ntfBatt; portEXIT_CRITICAL(&ntfMux);
    char hb[24];                                      // + заряд
    if (pc && batt >= 0) snprintf(hb, sizeof hb, "ТЕЛЕФОН %d%%", batt);
    else if (pc)         snprintf(hb, sizeof hb, "ТЕЛЕФОН");
    else                 snprintf(hb, sizeof hb, "НЕТ ТЕЛЕФОНА");
    lv_label_set_text(msgHdrStatus, hb);
    lv_obj_set_style_text_color(msgHdrStatus, lv_color_hex(pc ? C_GREEN : C_DIM), 0);
    lv_obj_align(msgHdrStatus, LV_ALIGN_TOP_RIGHT, -6, 0);
  }
  if (ntfSeq != msgBuiltSeq) {
    msgRebuild();
    lvOom = false;                                // runtime-пересборка не должна «закрывать» пул
  }
}

static void msgScroll(int dy) {
  if (msgList) lv_obj_scroll_by(msgList, 0, dy, LV_ANIM_ON);
}

// ---------- Тост-уведомление и оверлей звонка ----------
static void toastHide() {
  if (toast) { lv_obj_del(toast); toast = nullptr; }
  toastActive = false;
}

static void callHide() {
  if (callOv) { lv_obj_del(callOv); callOv = nullptr; }
}

static void toastShowLatest() {
  NtfRec m;
  uint8_t cnt;
  portENTER_CRITICAL(&ntfMux);
  cnt = ntfCount;
  if (cnt) m = ntfBuf[(ntfHead + NTF_MAX - 1) % NTF_MAX];
  portEXIT_CRITICAL(&ntfMux);
  if (!cnt) return;
  toastHide();
  // тост НА ВЕСЬ ЭКРАН и крупнее — отправитель 24 pt цветом
  // типа, текст 24 pt с переносом до 3 строк, время в правом углу.
  lv_obj_t *t = box(lv_layer_top(), 0, 0, SW, SH, C_BG, 0);
  if (!t) { lvOom = false; return; }
  lv_obj_set_style_border_width(t, 2, 0);
  lv_obj_set_style_border_color(t, lv_color_hex(m.type ? C_AMBER : C_CYAN), 0);
  lv_obj_set_style_border_opa(t, LV_OPA_COVER, 0);
  char tb[8]; msgFmtTime(m.wall, tb, sizeof tb);
  lbl(t, tb, 14, C_DIM, -6, 6, LV_ALIGN_TOP_RIGHT);
  int chipW = m.app[0] ? tagChip(t, 12, 8, m.app) : 0;   // 
  lv_obj_t *w = lbl(t, m.who, 24, m.type ? C_AMBER : C_CYAN, chipW ? 12 + chipW + 8 : 12, 6);
  if (w) { lv_obj_set_width(w, chipW ? 300 : 320); lv_label_set_long_mode(w, LV_LABEL_LONG_DOT); }
  lv_obj_t *tx = lbl(t, m.text, 24, C_TXT, 12, 40);
  if (tx) { lv_obj_set_width(tx, 404); lv_label_set_long_mode(tx, LV_LABEL_LONG_WRAP); }
  toast = t;
  toastUntil = millis() + 7000;      // держится 7 с
  toastActive = true;
  lvOom = false;
}

static void callShow() {
  char who[32], num[24];
  portENTER_CRITICAL(&ntfMux);
  memcpy(who, ntfCallWho, sizeof who - 1); who[sizeof who - 1] = 0;
  memcpy(num, ntfCallNum, sizeof num - 1); num[sizeof num - 1] = 0;
  portEXIT_CRITICAL(&ntfMux);
  callHide();
  lv_obj_t *t = box(lv_layer_top(), 0, 0, SW, SH, C_BG, 0);
  if (!t) { lvOom = false; return; }
  lv_obj_set_style_border_width(t, 2, 0);
  lv_obj_set_style_border_color(t, lv_color_hex(C_RED), 0);
  lv_obj_set_style_border_opa(t, LV_OPA_COVER, 0);
  lbl(t, "ВХОДЯЩИЙ ЗВОНОК", 14, C_AMBER, 0, 4, LV_ALIGN_TOP_MID);
  const char *nm = who[0] ? who : (num[0] ? num : "Неизвестный абонент");
  // имя/номер крупно: имя 32 pt, номер 24 pt (шрифт rus32)
  lv_obj_t *n = lbl(t, nm, 32, C_TXT, 0, 22, LV_ALIGN_TOP_MID);
  if (n) { lv_obj_set_width(n, 412); lv_label_set_long_mode(n, LV_LABEL_LONG_DOT); }
  if (num[0]) {
    lv_obj_t *nu = lbl(t, num, 24, C_CYAN, 0, 66, LV_ALIGN_TOP_MID);
    if (nu) { lv_obj_set_width(nu, 412); lv_label_set_long_mode(nu, LV_LABEL_LONG_DOT); }
  }
  lbl(t, "ОК — ОТКЛОНИТЬ", 14, C_DIM, 0, 114, LV_ALIGN_TOP_MID);
  lv_obj_move_foreground(t);
  callOv = t;
  lvOom = false;
}

static void ntfRejectCall() {
  if (ntfCmd && phoneConnected()) {
    ntfCmd->setValue((const uint8_t *)"R", 1);
    ntfCmd->notify();
    Serial.println("NTF: reject -> phone");
  }
  ntfSetCall(false, nullptr, 0, nullptr, 0);
  callHide();
}

static void ntfUiTick() {
  static bool phoneWas = false;
  bool pc = phoneConnected();
  if (phoneWas && !pc) ntfSetCall(false, nullptr, 0, nullptr, 0);
  phoneWas = pc;

  uint32_t s = ntfSeq;
  if (s != toastSeq) {
    if (ntfCall || cur == SCR_MSG || !cfg.ntfOn) toastSeq = s;   // 
    else { toastShowLatest(); toastSeq = s; }
  }
  if (ntfCall) {
    if (toast) toastHide();
    if (cfg.ntfOn) { if (!callOv) callShow(); }                  // 
    else if (callOv) callHide();
  } else if (callOv) {
    callHide();
  }
  if (toast && (int32_t)(millis() - toastUntil) >= 0) toastHide();
}

static void buildMsg() {
  lv_obj_t *s = newscr(SCR_MSG); scr[SCR_MSG] = s;
  if (!s) return;                                // 
  lbl(s, "СООБЩЕНИЯ", 14, C_DIM, 6, 6);
  // ЧАСЫ по центру шапки — между заголовком и «ТЕЛЕФОН %», 24 pt
  msgClock = lbl(s, "--:--", 24, C_TXT, 0, 0, LV_ALIGN_TOP_MID);
  // LVGL 9: lv_label_set_align/LV_LABEL_ALIGN_* удалены — выравнивание текста
  // через стиль (lv_obj_set_style_text_align работает и в 8.3, и в 9.x)
  if (msgClock) { lv_obj_set_width(msgClock, 90); lv_obj_set_style_text_align(msgClock, LV_TEXT_ALIGN_CENTER, 0); }
  msgClockBuf[0] = 0;                            // кэш пуст — msgRefresh подставит
  msgHdrStatus = lbl(s, "НЕТ ТЕЛЕФОНА", 14, C_DIM, -6, 6, LV_ALIGN_TOP_RIGHT);
  msgList = lv_obj_create(s);
  if (!msgList) lvOom = true;                    // 
  else {
    lv_obj_set_pos(msgList, 0, 30);               // ниже высоких часов в шапке
    lv_obj_set_size(msgList, SW, SH - 30);
    lv_obj_set_style_bg_color(msgList, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(msgList, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(msgList, 0, 0);
    lv_obj_set_style_pad_all(msgList, 0, 0);
    lv_obj_set_style_radius(msgList, 0, 0);
    lv_obj_set_scrollbar_mode(msgList, LV_SCROLLBAR_MODE_AUTO);
    msgRebuild();
    msgRefresh();
  }
  if (lvOom) {
    buildFail(SCR_MSG);
    msgList = nullptr; msgHdrStatus = nullptr; msgEmpty = nullptr; msgClock = nullptr;
  }
}

// ---------- Экран 6: КОНТРОЛЛЕР (привязка по MAC) ----------
// Строка 0 — «АВТО» (любой контроллер), ниже — найденные при сканировании
// Fardriver с MAC и RSSI. Энкодер листает, OK — привязать, BACK — назад.
// Скан запускается при входе (fdScanReq) и выполняется в задаче fardriver.
static void ctrlRefresh() {
  if (!ctrlStatus) return;
  int cnt = fdCandCount;
  int total = 1 + cnt;
  if (ctrlSel >= total) ctrlSel = total - 1;
  if (ctrlSel < 0) ctrlSel = 0;
  if (ctrlSel < ctrlTop) ctrlTop = ctrlSel;
  if (ctrlSel >= ctrlTop + 3) ctrlTop = ctrlSel - 2;
  if (ctrlTop < 0) ctrlTop = 0;

  bool scanning = (uint32_t)(millis() - fdScanStartedAt) < 3500;
  if (scanning) {
    lv_label_set_text(ctrlStatus, "ПОИСК КОНТРОЛЛЕРОВ...");
    lv_obj_set_style_text_color(ctrlStatus, lv_color_hex(C_AMBER), 0);
  } else if (!cnt) {
    lv_label_set_text(ctrlStatus, "КОНТРОЛЛЕРЫ НЕ НАЙДЕНЫ (выйдите и войдите снова)");
    lv_obj_set_style_text_color(ctrlStatus, lv_color_hex(C_RED), 0);
  } else {
    lv_label_set_text(ctrlStatus, "ВЫБЕРИТЕ КОНТРОЛЛЕР, OK — ПРИВЯЗАТЬ");
    lv_obj_set_style_text_color(ctrlStatus, lv_color_hex(C_CYAN), 0);
  }

  char macs[FD_MAX_CAND][18];
  int8_t rssis[FD_MAX_CAND];
  portENTER_CRITICAL(&candMux);
  int have = fdCandCount;
  for (int i = 0; i < have && i < FD_MAX_CAND; i++) {
    memcpy(macs[i], fdCandMac[i], sizeof macs[i]);
    rssis[i] = fdCandRssi[i];
  }
  portEXIT_CRITICAL(&candMux);

  for (int i = 0; i < 3; i++) {
    int idx = ctrlTop + i;
    bool valid = idx < total;
    char b[56];
    b[0] = 0;
    if (valid && idx == 0) {
      snprintf(b, sizeof b, "АВТО — любой контроллер");
    } else if (valid && idx <= have) {
      char mark = (cfg.fdMac[0] && fdMacEq(cfg.fdMac, macs[idx - 1])) ? '*' : ' ';
      snprintf(b, sizeof b, "%c%s  %d дБм", mark, macs[idx - 1], (int)rssis[idx - 1]);
    }
    if (ctrlRow[i]) {
      lv_label_set_text(ctrlRow[i], b);
      lv_obj_set_style_text_color(ctrlRow[i],
          lv_color_hex(valid && idx == ctrlSel ? C_TXT : C_DIM), 0);
    }
    if (ctrlBox[i])
      lv_obj_set_style_bg_color(ctrlBox[i],
          lv_color_hex(valid && idx == ctrlSel ? 0x0E2A33 : C_CARD), 0);
  }
}

static void buildCtrl() {
  lv_obj_t *s = newscr(SCR_CTRL); scr[SCR_CTRL] = s;
  if (!s) return;
  lbl(s, "КОНТРОЛЛЕР", 14, C_DIM, 6, 4);
  ctrlStatus = lbl(s, "ПОИСК...", 14, C_AMBER, 6, 22);
  for (int i = 0; i < 3; i++) {
    ctrlBox[i] = box(s, 6, 44 + i * 30, 416, 28, C_CARD, 4);
    ctrlRow[i] = lbl(ctrlBox[i], "", 14, C_TXT, 8, 0, LV_ALIGN_LEFT_MID);
  }
  // если уже есть привязка — подсветить её строку
  ctrlSel = 0; ctrlTop = 0;
  if (cfg.fdMac[0]) {
    portENTER_CRITICAL(&candMux);
    for (int i = 0; i < fdCandCount; i++)
      if (fdMacEq(cfg.fdMac, fdCandMac[i])) { ctrlSel = i + 1; break; }
    portEXIT_CRITICAL(&candMux);
  }
  ctrlRefresh();
  if (lvOom) {
    buildFail(SCR_CTRL);
    ctrlStatus = nullptr;
    for (int i = 0; i < 3; i++) { ctrlBox[i] = nullptr; ctrlRow[i] = nullptr; }
  }
}

// диспетчер ленивого построения экранов (как в рабочей версии)
static void buildScreen(int i) {
  switch (i) {
    case SCR_RIDE: buildRide(); break;
    case SCR_SET:  buildSet();  break;
    case SCR_DATA: buildData(); break;
    case SCR_LINK: buildLink(); break;
    case SCR_MSG:  buildMsg();  break;
    case SCR_CTRL: buildCtrl(); break;
  }
}

// смена DAY/NIGHT — перестраиваем ТОЛЬКО активный экран
// (ещё не построенные получат новую палитру при своей сборке), без утечек.
static void rebuildAllScreens() {
  toastHide();                                    // цвета верхнего слоя не перестраиваются
  callHide();
  lv_obj_t *old = scr[cur];
  buildScreen(cur);                             // новый активный экран
  if (!scr[cur]) { scr[cur] = old; return; }     // память кончилась — оставляем старый
  lv_scr_load(scr[cur]);
  if (old) lv_obj_del(old);                     // старый удаляем ПОСЛЕ загрузки нового
}

// энкодер листает ТОЛЬКО информационные экраны (SETTINGS пропускается;
// вход в настройки — удержание кнопки до 5 c, : срабатывает автоматически)
static int cycle(int from, int d) {
  int n = from;
  do { n = (n + d + NSCR) % NSCR; } while (n == SCR_SET || n == SCR_CTRL);
  return n;
}

// переход с ленивым построением: нужный экран строится при
// переходе, предыдущий удаляется — в пуле LVGL живёт максимум один экран.
static void go(int n) {
  n = (n + NSCR) % NSCR;
  if (n == SCR_MSG) toastHide();                   // на экран СООБЩЕНИЯ — без тоста
  if (n == cur && scr[cur]) return;
  int oldIdx = cur;                             // индекс СТАРОГО экрана
  lv_obj_t *old = scr[oldIdx];
  cur = n;
  sHl = 0; sEdit = -1; resetConfirm = false; resetTarget = -1;
  if (!scr[n]) buildScreen(n);                  // ленивая сборка нового
  if (!scr[n]) {                                // не собрался — остаёмся на старом
    Serial.println("UI: screen build FAILED (LVGL out of memory?)");
    cur = oldIdx;
    return;
  }
  lv_scr_load(scr[n]);
  if (old) { lv_obj_del(old); scr[oldIdx] = NULL; }   // правильный индекс!
  if (oldIdx == SCR_SET) {                      // чистим висячие
    setList = nullptr;                           // указатели строк настроек
    for (int k = 0; k < 12; k++) { sRow[k] = nullptr; sVal[k] = nullptr; }
  }
  if (oldIdx == SCR_MSG) {                      // чистим висячие указатели
    msgList = nullptr; msgHdrStatus = nullptr; msgEmpty = nullptr; msgClock = nullptr;
  }
  if (oldIdx == SCR_CTRL) {                     // чистим висячие указатели
    ctrlStatus = nullptr;
    for (int k = 0; k < 3; k++) { ctrlBox[k] = nullptr; ctrlRow[k] = nullptr; }
  }
  if (n == SCR_SET) setRefresh();
  if (n == SCR_CTRL) ctrlRefresh();
  lv_refr_now(NULL);                            // из рабочей версии: без «пролётов»
}

static float dispSpeed() { return cfg.mph ? t.speed * 0.621371f : t.speed; }

// заряд АКБ — приоритет у SOC контроллера, иначе оценка по напряжению
// (13S Li-ion: 54.6 В = 100%, 42 В = 0%)
static int socPct() {
  if (t.link && t.soc > 0 && t.soc <= 100) return t.soc;
  if (t.volt > 20.0f) {
    int p = (int)((t.volt - BAT_VMIN) / (BAT_VMAX - BAT_VMIN) * 100.0f);
    return constrain(p, 0, 100);
  }
  return 0;
}

// запас хода, км. Остаток энергии = 21 Ач * U * SOC. Расход — по
// среднему Wh/km за поездку, при его отсутствии — по текущим W и скорости.
static float rangeKm(int soc) {
  if (!t.link || soc <= 0) return -1;
  float Erem = BAT_AH * t.volt * soc / 100.0f;          // Вт*ч
  float rng = -1;
  if (t.trip > 0.5f && t.whkm > 0.5f)      rng = Erem / t.whkm;
  else if (t.pEma > 80.0f && t.speed > 1.5f) rng = Erem / t.pEma * t.speed;
  if (rng > 999) rng = 999;
  return rng;
}

static void fmtTime(uint32_t s, char *o, int n) {
  if (s >= 3600) snprintf(o, n, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)((s % 3600) / 60), (unsigned)(s % 60));
  else            snprintf(o, n, "%02u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}

static void updateUI() {
  ntfUiTick();                                    // тост/звонок/таймауты
  if (!scr[cur]) return;
  char b[32];
  bool warn = (t.motT > cfg.motWarn) || (t.link && t.soc < cfg.socWarn);

  if (cur == SCR_RIDE) {
    // --- полоса заряда АКБ (30 квадратиков, цвет по уровню) ---
    int soc = t.link ? socPct() : -1;                    // -1 = нет данных
    int lit = soc < 0 ? 0 : (soc * 30 + 50) / 100;
    uint32_t bc = soc >= 70 ? C_GREEN : soc >= 40 ? C_AMBER :
                  soc >= 15 ? C_ORNG : C_RED;
    for (int i = 0; i < 30; i++)
      lv_obj_set_style_bg_color(seg[i], lv_color_hex(i < lit ? bc : C_OFF), 0);

    if (rSoc) {
      if (soc >= 0) {
        snprintf(b, sizeof b, "%d%%", soc);
        lv_obj_set_style_text_color(rSoc, lv_color_hex(bc), 0);
      } else {
        snprintf(b, sizeof b, "--%%");
        lv_obj_set_style_text_color(rSoc, lv_color_hex(C_DIM), 0);
      }
      relabel(rSoc, b, LV_ALIGN_TOP_RIGHT, -6, 16);   // правый край
    }
    if (rBt) {
      lv_label_set_text(rBt, t.link ? "ОНЛАЙН" : (fdConn ? "ПОДКЛ" : "ПОИСК"));
      lv_obj_set_style_text_color(rBt,
          lv_color_hex(t.link ? C_GREEN : (fdConn ? C_AMBER : C_DIM)), 0);
    }

    // + : режим — ОДНА надпись, его цветом:
    // 1=ЭКО (зелёный), 2=ДРАЙВ (жёлтый), >=3=ПАУЭР (красный);
    // без связи — серое «---»
    if (gMode) {
      const char *mt = t.link ? (t.gear == 1 ? "ЭКО" : t.gear == 2 ? "ДРАЙВ" : "ПАУЭР") : "---";
      relabel(gMode, mt, LV_ALIGN_TOP_LEFT, 60, 12);
      lv_obj_set_style_text_color(gMode, lv_color_hex(!t.link ? C_DIM :
          t.gear == 1 ? C_GREEN : t.gear == 2 ? C_AMBER : C_RED), 0);
    }

    // --- спидометр (только цифры; speed_120 + центр) ---
    snprintf(b, sizeof b, "%.0f", dispSpeed());
    if (rSpeed) {                                    // NULL-безопасность
      relabel(rSpeed, b, LV_ALIGN_CENTER, 0, 1);     // центр y=72 — не задевает полосу
      lv_obj_set_style_text_color(rSpeed, lv_color_hex(C_TXT), 0);   // всегда белый
    }

    // --- левая колонка: температуры мотора/контроллера ---
    snprintf(b, sizeof b, t.link ? "%d°" : "--", t.motT);
    relabel(rMot, b, LV_ALIGN_TOP_RIGHT, -(SW - 140), 34);
    lv_obj_set_style_text_color(rMot, lv_color_hex(t.link && t.motT > cfg.motWarn ? C_RED : C_TXT), 0);
    snprintf(b, sizeof b, t.link ? "%d°" : "--", t.ctlT);
    relabel(rCtl, b, LV_ALIGN_TOP_RIGHT, -(SW - 140), 60);
    lv_obj_set_style_text_color(rCtl, lv_color_hex(t.link && t.ctlT > cfg.motWarn + 10 ? C_RED : C_TXT), 0);

    float rng = rangeKm(soc);
    if (rng > 0) snprintf(b, sizeof b, "%.0f км", rng);
    else         snprintf(b, sizeof b, "--");
    relabel(rRange, b, LV_ALIGN_TOP_RIGHT, -(SW - 140), 86);

    // --- нижняя полоса: [значок АКБ + вольты] | ватты | амперы ---
    snprintf(b, sizeof b, t.link ? "%.1f" : "--", t.volt);
    relabel(rVolt, b, LV_ALIGN_RIGHT_MID, -6, 0);
    if (rBattIc) lv_obj_set_style_text_color(rBattIc, lv_color_hex(soc >= 0 ? bc : C_DIM), 0);
    snprintf(b, sizeof b, "%.0f Вт", t.power);
    relabel(rPwr, b, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_text_color(rPwr, lv_color_hex(t.regen ? C_GREEN : C_AMBER), 0);
    snprintf(b, sizeof b, "%.0f А", t.curr);   // без десятых
    relabel(rCur, b, LV_ALIGN_CENTER, 0, 0);

    // --- правая колонка: пробег ---
    snprintf(b, sizeof b, t.trip < 99.95f ? "%.1f км" : "%.0f км", t.trip);  // >=100 км — без десятых, не наезжает на «ПРОБЕГ»
    relabel(rTrip, b, LV_ALIGN_TOP_RIGHT, -8, 34);
    snprintf(b, sizeof b, "%.0f км", odoKm);
    relabel(rOdo, b, LV_ALIGN_TOP_RIGHT, -8, 86);
    if (cfg.mph) snprintf(b, sizeof b, "%.0f миль/ч", t.vmax * 0.621371f);
    else         snprintf(b, sizeof b, "%.0f км/ч", t.vmax);
    relabel(rVmax, b, LV_ALIGN_TOP_RIGHT, -8, 60);
  }
  else if (cur == SCR_SET) {
    setRefresh();
  }
  else if (cur == SCR_DATA) {
    snprintf(b, sizeof b, "%.2f км", t.trip); lv_label_set_text(iV[0], b);
    fmtTime((uint32_t)t.tripSec, b, sizeof b); lv_label_set_text(iV[1], b);
    snprintf(b, sizeof b, "%.0f", cfg.mph ? t.avg * 0.621371f : t.avg); lv_label_set_text(iV[2], b);
    snprintf(b, sizeof b, "%.0f", cfg.mph ? t.vmax * 0.621371f : t.vmax); lv_label_set_text(iV[3], b);
    snprintf(b, sizeof b, "%.0f км", odoKm); lv_label_set_text(iV[4], b);
    snprintf(b, sizeof b, "%.1f Вт/км", t.whkm); lv_label_set_text(iV[5], b);
    snprintf(b, sizeof b, "%.0f Вт", t.peakPwr); lv_label_set_text(iV[6], b);
    snprintf(b, sizeof b, "%.1f А", t.peakCurr); lv_label_set_text(iV[7], b);
    snprintf(b, sizeof b, "%d°C", (int)t.maxMotT); lv_label_set_text(iV[8], b);
    snprintf(b, sizeof b, "%d°C", (int)t.maxCtlT); lv_label_set_text(iV[9], b);
    // новые плитки GEAR и SOC
    snprintf(b, sizeof b, "%s", !t.link ? "-" : (t.gear == 1) ? "ЭКО" :
             (t.gear == 2) ? "ДРАЙВ" : "ПАУЭР");
    lv_label_set_text(iV[10], b);
    lv_obj_set_style_text_color(iV[10], lv_color_hex(!t.link ? C_DIM :
             (t.gear == 1) ? C_GREEN : (t.gear == 2) ? C_AMBER : C_RED), 0);
    int socv = t.link ? socPct() : -1;
    if (socv >= 0) snprintf(b, sizeof b, "%d%%", socv);
    else           snprintf(b, sizeof b, "--");
    lv_label_set_text(iV[11], b);
  }
  else if (cur == SCR_MSG) {
    msgRefresh();                                 // шапка + пересборка при новом
  }
  else if (cur == SCR_CTRL) {
    ctrlRefresh();                                // список контроллеров + статус
  }
  else {
    lv_label_set_text(lV[0], fdBroken ? "БЕЗ BLE" :
                      (!fdConn ? "ПОИСК" : (fdLinked() ? "СВЯЗЬ" : "ПОДКЛ")));   // RESCAN и SCAN слились в «ПОИСК»
    lv_obj_set_style_text_color(lV[0], lv_color_hex(fdLinked() ? C_GREEN : C_AMBER), 0);
    snprintf(b, sizeof b, "%u", (unsigned)fdOk);  lv_label_set_text(lV[1], b);
    snprintf(b, sizeof b, "%u", (unsigned)fdBad); lv_label_set_text(lV[2], b);
    snprintf(b, sizeof b, "%u мс", (unsigned)(millis() - fdLastPkt)); lv_label_set_text(lV[3], b);
    int rssi = 0;
    if (fdClient && fdClient->isConnected()) rssi = fdClient->getRssi();
    snprintf(b, sizeof b, "%d дБм", rssi); lv_label_set_text(lV[4], b);
    lv_label_set_text(lV[5], fdBroken ? "ОТКЛ" : fdMac);
    lv_label_set_text(lV[6], t.link ? "ОНЛАЙН" : "НЕТ");
    snprintf(b, sizeof b, "%d / %d°C", t.motT, t.ctlT); lv_label_set_text(lV[7], b);
    lv_label_set_text(lV[8], !t.link ? "НЕТ СВЯЗИ - ЖДУ ДАННЫЕ" : (warn ? "ЕСТЬ ПРЕДУПРЕЖДЕНИЕ" : "ПРЕДУПРЕЖДЕНИЙ НЕТ"));
    lv_obj_set_style_text_color(lV[8], lv_color_hex(!t.link ? C_AMBER : (warn ? C_RED : C_GREEN)), 0);
  }
}

static uint32_t lastTick = 0, lastUi = 0, lastSim = 0;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[BOOT] serial ok (v17)");
  esp_reset_reason_t rr = esp_reset_reason();
  Serial.printf("[BOOT] reset reason=%d%s\n", (int)rr,
                rr == ESP_RST_PANIC ? " (CRASH/panic)" :
                rr == ESP_RST_SW    ? " (SW reset)" : "");
  loadCfg();
  Serial.println("[BOOT] cfg loaded");
  loadTripData();          // пробег/максимум/пики из NVS — до построения экранов

  pinMode(BL_PIN, OUTPUT);
  ledcAttach(BL_PIN, 2000, 8);          // ядро ESP32 3.x
  setBrightness(cfg.bright);
  Serial.println("[BOOT] pwm ok");

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_BTN, INPUT_PULLUP);
  encState = (uint8_t)(((digitalRead(ENC_A) ? 1 : 0) << 1) | (digitalRead(ENC_B) ? 1 : 0));
  // безопасный режим — кнопка зажата при подаче питания -> BLE off
  bool safeMode = (digitalRead(ENC_BTN) == LOW);

  if (!gfx->begin()) { Serial.println("gfx FAILED"); while (1) delay(1000); }
  gfx->setRotation(ROT);
  gfx->fillScreen(0x0000);
  Serial.println("[BOOT] gfx ok");

  lv_init();
  lv_disp_draw_buf_init(&dbuf, buf, NULL, SW * 16);
  static lv_disp_drv_t drv;
  lv_disp_drv_init(&drv);
  drv.hor_res = SW; drv.ver_res = SH;
  drv.flush_cb = my_flush; drv.draw_buf = &dbuf;
  lv_disp_drv_register(&drv);
  Serial.println("[BOOT] lvgl ok");
  Serial.printf("[BOOT] heap=%u before UI\n", (unsigned)ESP.getFreeHeap());
#if !LV_MEM_CUSTOM
  { lv_mem_monitor_t mon; lv_mem_monitor(&mon);
    Serial.printf("[BOOT] lvgl pool free: %u of %u bytes\n",
                  (unsigned)mon.free_size, (unsigned)mon.total_size); }
#endif

  // при старте строится ТОЛЬКО экран RIDE — как в
  // первоначальной рабочей версии. Остальные создаются лениво при
  // переходе go(), предыдущий удаляется. (Прежняя схема «все 4 сразу»
  // исчерпывала пул LVGL -> lv_obj_create возвращал NULL ->
  // StoreProhibited EXCVADDR 0x24 -> белый boot loop.)
  cur = SCR_RIDE;
  buildScreen(SCR_RIDE);
  if (scr[SCR_RIDE]) {
    lv_scr_load(scr[SCR_RIDE]);
    Serial.println("[BOOT] ride built (lazy)");
  } else {
    Serial.println("[BOOT] ride build FAILED (LVGL out of memory?)");
  }

  lastTick = lastSim = lastUi = millis();
  updateUI();
  Serial.println("[BOOT] ui ok");

  if (safeMode) {
    fdBroken = true;
    Serial.println("[BOOT] SAFE MODE: BLE пропущен (кнопка зажата)");
  } else {
    fdBegin();                             // NimBLE + задача fardriver (ядро 0)
    if (fdBroken) Serial.println("[BOOT] BLE OFF — UI работает без телеметрии");
  }

  Serial.printf("[BOOT] boot ok, heap=%u\n", (unsigned)ESP.getFreeHeap());
  Serial.printf("motor: %d poles, gear %.2f, wheel %.2f m\n", cfg.poles * 2, GEAR_RATIO, cfg.wheel);
  Serial.println("ready: rotate encoder, watch ENC/FD logs; cmds 0-5/n");
}

// ================= LOOP =================
void loop() {
  uint32_t now = millis();
  lv_tick_inc(now - lastTick); lastTick = now;
  lv_timer_handler();

  if (fdTaskH == nullptr) fdPollOnce();   // запасной режим без задачи

  if (now - lastSim >= 100) { float dt = (now - lastSim) / 1000.0f; lastSim = now; syncData(dt); }
  if (now - lastUi  >= 250) { lastUi = now; updateUI(); }

  // запросы от BLE-задачи и периодическое сохранение пробега — только здесь
  if (nvsSaveReq) {
    nvsSaveReq = false;
    saveCfg();
    saveTripData();
  }
  if (brightReq) { brightReq = false; setBrightness(cfg.bright); }
  if (uiPaletteReq) {
    uiPaletteReq = false;
    applyPalette();
    rebuildAllScreens();
  }
  if (ntfStateReq) { ntfStateReq = false; ntfSendState(); }
  if (ntfAckReq) {
    uint8_t a = ntfAckReq; ntfAckReq = 0;
    ntfSend(a == 1 ? "OK|S" : a == 2 ? "OK|D" : a == 3 ? "OK|Z" : "OK|L");
  }
  if (tripDirty && t.link && (uint32_t)(millis() - lastTripSave) > 60000) saveTripData();

  // демо-режим (автопрокрутка экранов) полностью удалён —
  // экран меняется только энкодером или удержанием кнопки.

  Ev ev = pollInput();
  if (ev != EV_NONE) {
    if (callOv) {                                    // звонок блокирует всё, кроме OK
      if (ev == EV_OK) ntfRejectCall();
    } else if (toastActive && ev == EV_OK && cur != SCR_SET) {
      toastHide();                                   // OK — открыть СООБЩЕНИЯ
      go(SCR_MSG);
    } else switch (ev) {
      case EV_UP:
      case EV_DOWN: {
        if (cur == SCR_CTRL) {                            // список контроллеров
          int total = 1 + fdCandCount;
          ctrlSel = (ctrlSel + (ev == EV_DOWN ? 1 : -1) + total) % total;
          ctrlRefresh();
        } else if (cur == SCR_SET && sEdit >= 0) {        // изменение значения
          setStep(sEdit, (ev == EV_UP) ? -1 : +1);        // по часовой = увеличить
          setRefresh();
        } else if (cur == SCR_SET) {                      // навигация по списку
          sHl = (sHl + (ev == EV_DOWN ? 1 : -1) + 12) % 12;   // 12 строк
          setRefresh();
        } else if (cur == SCR_MSG) {                      // прокрутка списка
          msgScroll(ev == EV_DOWN ? -42 : +42);
        } else {                                          // листаем информационные
          go(cycle(cur, (ev == EV_DOWN) ? +1 : -1));      // (настройки/контроллер пропускаются)
        }
      } break;

      case EV_OK: {
        if (cur == SCR_SET) {
          if (sHl == 8) {                                 // КОНТРОЛЛЕР — экран выбора
            fdScanReq = true;
            fdScanStartedAt = millis();
            ctrlSel = 0; ctrlTop = 0;
            go(SCR_CTRL);
          } else if (sEdit >= 0) {                        // выход из редактирования
            sEdit = -1;
            saveCfg();
          } else if (sHl >= 9) {                          // сбросы 9/10/11
            if (!resetConfirm) {
              resetConfirm = true; resetTarget = sHl;
            } else {
              int kind = resetTarget == 9 ? 0 : resetTarget == 10 ? 1 : 2;
              resetTripKind(kind);
              Serial.printf("RESET %s done\n", kind == 0 ? "ПРОБЕГ" :
                             kind == 1 ? "МАКС" : "ВСЕГО");
              resetConfirm = false; resetTarget = -1;
              saveTripData();
              saveCfg();
            }
          } else {
            sEdit = sHl;                                  // вход в редактирование
          }
          setRefresh();
        } else if (cur == SCR_CTRL) {                     // привязать выбранный контроллер
          if (ctrlSel == 0) cfg.fdMac[0] = 0;
          else {
            portENTER_CRITICAL(&candMux);
            if (ctrlSel <= fdCandCount)
              strlcpy(cfg.fdMac, fdCandMac[ctrlSel - 1], sizeof cfg.fdMac);
            portEXIT_CRITICAL(&candMux);
          }
          saveCfg();
          if (fdConn && cfg.fdMac[0] && !fdMacEq(cfg.fdMac, fdMac)) fdRebindReq = true;
          if (fdConn && !cfg.fdMac[0]) fdRebindReq = true;  // АВТО: переподключиться
          Serial.printf("NTF: bind selected: %s\n", cfg.fdMac[0] ? cfg.fdMac : "AUTO");
          go(SCR_SET);
        } else if (cur == SCR_MSG) {                      // OK — назад, на главный
          go(SCR_RIDE);
        }                                                // вне настроек OK ничего не делает
      } break;

      case EV_BACK: {         // авто через 2 c удержания — «назад», на главный
        if (cur == SCR_SET) {
          if (sEdit >= 0) {                              // выход из редактирования
            sEdit = -1; resetConfirm = false; resetTarget = -1;
            setRefresh();
          } else {
            saveCfg(); go(SCR_RIDE);
          }
        } else if (cur == SCR_CTRL) {                    // из выбора контроллера — назад
          go(SCR_SET);
        } else if (cur != SCR_RIDE) {
          go(SCR_RIDE);
        }
      } break;

      case EV_NEXT: {         // авто через 5 c удержания — вход в настройки / выход
        if (cur == SCR_SET) { saveCfg(); go(SCR_RIDE); }
        else if (cur == SCR_CTRL) go(SCR_SET);
        else                 go(SCR_SET);
      } break;

      case EV_RESET: {        // авто через 10 c удержания — сброс TRIP + VMAX + ODO
        if (cur == SCR_CTRL) break;                      // не сбрасывать во время выбора
        resetTripKind(3);
        saveTripData();
        saveCfg();
        Serial.println("RESET ALL: trip + vmax + odo");
        if (cur == SCR_SET) setRefresh();
      } break;

      default: break;
    }
  }

  // серийные отладочные команды
  if (Serial.available()) {
    char c = Serial.read();
    if (c >= '0' && c <= '5') {
      if (c == '5') { fdScanReq = true; fdScanStartedAt = millis(); }
      go(c - '0');
    }
    else if (c == 'n') go(cycle(cur, +1));
  }

  delay(2);   // ~500 Гц опрос энкодера — достаточно для механики KY-040
}
