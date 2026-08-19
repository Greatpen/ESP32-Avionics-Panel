#include <lvgl.h>
#include <LovyanGFX.hpp>
#include <lgfx/v1/platforms/esp32s3/Panel_RGB.hpp>
#include <lgfx/v1/platforms/esp32s3/Bus_RGB.hpp>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include "ui.h"

// ============================================================
// 1. ディスプレイ設定 (LovyanGFX)
// ============================================================
class LGFX : public lgfx::LGFX_Device
{
public:
  lgfx::Bus_RGB     _bus_instance;
  lgfx::Panel_RGB   _panel_instance;

  LGFX(void)
  {
    {
      auto cfg = _bus_instance.config();
      cfg.panel = &_panel_instance;
      cfg.pin_d0  = GPIO_NUM_15; cfg.pin_d1  = GPIO_NUM_7;  cfg.pin_d2  = GPIO_NUM_6;
      cfg.pin_d3  = GPIO_NUM_5;  cfg.pin_d4  = GPIO_NUM_4;  cfg.pin_d5  = GPIO_NUM_9;
      cfg.pin_d6  = GPIO_NUM_46; cfg.pin_d7  = GPIO_NUM_3;  cfg.pin_d8  = GPIO_NUM_8;
      cfg.pin_d9  = GPIO_NUM_16; cfg.pin_d10 = GPIO_NUM_1;  cfg.pin_d11 = GPIO_NUM_14;
      cfg.pin_d12 = GPIO_NUM_21; cfg.pin_d13 = GPIO_NUM_47; cfg.pin_d14 = GPIO_NUM_48;
      cfg.pin_d15 = GPIO_NUM_45;

      cfg.pin_henable = GPIO_NUM_41; cfg.pin_vsync   = GPIO_NUM_40; cfg.pin_hsync   = GPIO_NUM_39;
      cfg.pin_pclk    = GPIO_NUM_0;  cfg.freq_write  = 15000000;

      cfg.hsync_polarity    = 0; cfg.hsync_front_porch = 40; cfg.hsync_pulse_width = 48; cfg.hsync_back_porch  = 40;
      cfg.vsync_polarity    = 0; cfg.vsync_front_porch = 1;  cfg.vsync_pulse_width = 31; cfg.vsync_back_porch  = 13;
      cfg.pclk_active_neg   = 1; cfg.de_idle_high      = 0;  cfg.pclk_idle_high    = 0;
      _bus_instance.config(cfg);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.memory_width  = 800; cfg.memory_height = 480; cfg.panel_width  = 800; cfg.panel_height = 480;
      cfg.offset_x = 0; cfg.offset_y = 0;
      _panel_instance.config(cfg);
    }
    _panel_instance.setBus(&_bus_instance);
    setPanel(&_panel_instance);
  }
};

LGFX lcd;

// ============================================================
// 2. 基本設定とLVGL・タッチ変数
// ============================================================
#define TFT_BL 2
SPIClass& spi = SPI;

#include "touch.h" // lcd宣言の後に読み込む

static uint32_t screenWidth;
static uint32_t screenHeight;
static lv_disp_draw_buf_t draw_buf;
static lv_color_t disp_draw_buf[800 * 480 / 15];
static lv_disp_drv_t disp_drv;


// ============================================================
// 3. 通信受信用 設定と構造体 
// ============================================================
static constexpr int MAIN_UART_RX_PIN = 38;
static constexpr int MAIN_UART_TX_PIN = -1; 
static constexpr uint32_t MAIN_UART_BAUD = 115200;

HardwareSerial MainSerial(1);

static constexpr uint32_t AVN_TIMEOUT_MS = 1000;
static constexpr size_t AVN_MAX_LINE_LENGTH = 300;
static constexpr uint32_t DEBUG_PRINT_PERIOD_MS = 500;

enum AvnFieldIndex {
  AVN_FIELD_HEADER = 0, AVN_FIELD_SEQ, AVN_FIELD_TIME_MS, AVN_FIELD_BARO_ALT_M,
  AVN_FIELD_ULTRA_ALT_M, AVN_FIELD_AIRSPEED_MPS, AVN_FIELD_GPS_SPEED_MPS, AVN_FIELD_LATITUDE,
  AVN_FIELD_LONGITUDE, AVN_FIELD_ROLL_DEG, AVN_FIELD_PITCH_DEG, AVN_FIELD_YAW_DEG,
  AVN_FIELD_VBAT, AVN_FIELD_BLE_POWER_W, AVN_FIELD_BLE_CADENCE_RPM, AVN_FIELD_STATUS,
  AVN_FIELD_COUNT
};

struct ReceivedAvionicsData {
  uint32_t seq;
  uint32_t senderTimeMs;
  float baroAltM;
  float ultraAltM;
  float airspeedMps;
  float gpsSpeedMps;
  double latitude;
  double longitude;
  float rollDeg;
  float pitchDeg;
  float yawDeg;
  float vbat;
  int16_t blePowerW;
  float bleCadenceRpm;
  uint32_t status;
  bool packetValid;
  bool communicationOk;
  uint32_t receivedAtMs;
};

// 最新の受信データ
static ReceivedAvionicsData gAvionics;

struct ReceiverStatistics {
  uint32_t bytesReceived; uint32_t linesReceived; uint32_t validPackets;
  uint32_t checksumErrors; uint32_t formatErrors; uint32_t overflowErrors; uint32_t sequenceDrops;
};
static ReceiverStatistics gRxStats;

static String gLineBuffer;
static uint32_t gLastValidPacketMs = 0;
static uint32_t gLastDebugPrintMs = 0;
static bool gHasPreviousSeq = false;
static uint32_t gPreviousSeq = 0;

void initializeReceivedData() {
  gAvionics.seq = 0; gAvionics.senderTimeMs = 0; gAvionics.baroAltM = NAN; gAvionics.ultraAltM = NAN;
  gAvionics.airspeedMps = NAN; gAvionics.gpsSpeedMps = NAN; gAvionics.latitude = NAN; gAvionics.longitude = NAN;
  gAvionics.rollDeg = NAN; gAvionics.pitchDeg = NAN; gAvionics.yawDeg = NAN; gAvionics.vbat = NAN;
  gAvionics.blePowerW = 0; gAvionics.bleCadenceRpm = NAN; gAvionics.status = 0;
  gAvionics.packetValid = false; gAvionics.communicationOk = false; gAvionics.receivedAtMs = 0;
}

void initializeReceiverStatistics() {
  gRxStats.bytesReceived = 0; gRxStats.linesReceived = 0; gRxStats.validPackets = 0;
  gRxStats.checksumErrors = 0; gRxStats.formatErrors = 0; gRxStats.overflowErrors = 0; gRxStats.sequenceDrops = 0;
}

uint8_t calcChecksumXor(const String& body) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < body.length(); i++) checksum ^= static_cast<uint8_t>(body[i]);
  return checksum;
}

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool parseChecksumHex(const String& text, uint8_t& value) {
  if (text.length() != 2) return false;
  int high = hexValue(text[0]); int low = hexValue(text[1]);
  if (high < 0 || low < 0) return false;
  value = static_cast<uint8_t>((high << 4) | low);
  return true;
}

bool validateAvnPacket(const String& line, String& bodyOut) {
  if (!line.startsWith("$AVN,")) return false;
  int starIndex = line.lastIndexOf('*');
  if (starIndex < 0) return false;
  if (starIndex + 3 != static_cast<int>(line.length())) return false;
  String body = line.substring(1, starIndex);
  String checksumText = line.substring(starIndex + 1);
  uint8_t receivedChecksum = 0;
  if (!parseChecksumHex(checksumText, receivedChecksum)) return false;
  uint8_t calculatedChecksum = calcChecksumXor(body);
  if (receivedChecksum != calculatedChecksum) return false;
  bodyOut = body;
  return true;
}

bool splitCsv(const String& text, String fields[], size_t expectedFieldCount) {
  size_t fieldIndex = 0; int startIndex = 0;
  for (int i = 0; i <= static_cast<int>(text.length()); i++) {
    bool isSeparator = i == static_cast<int>(text.length()) || text[i] == ',';
    if (!isSeparator) continue;
    if (fieldIndex >= expectedFieldCount) return false;
    fields[fieldIndex] = text.substring(startIndex, i);
    fieldIndex++;
    startIndex = i + 1;
  }
  return fieldIndex == expectedFieldCount;
}

bool isNanText(const String& text) { return text.equalsIgnoreCase("nan"); }

bool parseFloatField(const String& text, float& value) {
  if (isNanText(text)) { value = NAN; return true; }
  if (text.length() == 0) return false;
  const char* start = text.c_str(); char* end = nullptr;
  float parsed = strtof(start, &end);
  if (end == start || *end != '\0') return false;
  value = parsed; return true;
}

bool parseDoubleField(const String& text, double& value) {
  if (isNanText(text)) { value = NAN; return true; }
  if (text.length() == 0) return false;
  const char* start = text.c_str(); char* end = nullptr;
  double parsed = strtod(start, &end);
  if (end == start || *end != '\0') return false;
  value = parsed; return true;
}

bool parseUint32Field(const String& text, uint32_t& value) {
  if (text.length() == 0) return false;
  const char* start = text.c_str(); char* end = nullptr;
  unsigned long parsed = strtoul(start, &end, 10);
  if (end == start || *end != '\0') return false;
  value = static_cast<uint32_t>(parsed); return true;
}

bool parseInt16Field(const String& text, int16_t& value) {
  if (text.length() == 0) return false;
  const char* start = text.c_str(); char* end = nullptr;
  long parsed = strtol(start, &end, 10);
  if (end == start || *end != '\0') return false;
  if (parsed < INT16_MIN || parsed > INT16_MAX) return false;
  value = static_cast<int16_t>(parsed); return true;
}

void updateSequenceStatistics(uint32_t currentSeq) {
  if (!gHasPreviousSeq) { gPreviousSeq = currentSeq; gHasPreviousSeq = true; return; }
  uint32_t expectedSeq = gPreviousSeq + 1;
  if (currentSeq != expectedSeq) {
    uint32_t difference = currentSeq - expectedSeq;
    if (difference < 10000) gRxStats.sequenceDrops += difference;
  }
  gPreviousSeq = currentSeq;
}

bool parseAvnBody(const String& body, ReceivedAvionicsData& output) {
  String fields[AVN_FIELD_COUNT];
  if (!splitCsv(body, fields, AVN_FIELD_COUNT)) return false;
  if (fields[AVN_FIELD_HEADER] != "AVN") return false;
  ReceivedAvionicsData parsed = output;
  if (!parseUint32Field(fields[AVN_FIELD_SEQ], parsed.seq)) return false;
  if (!parseUint32Field(fields[AVN_FIELD_TIME_MS], parsed.senderTimeMs)) return false;
  if (!parseFloatField(fields[AVN_FIELD_BARO_ALT_M], parsed.baroAltM)) return false;
  if (!parseFloatField(fields[AVN_FIELD_ULTRA_ALT_M], parsed.ultraAltM)) return false;
  if (!parseFloatField(fields[AVN_FIELD_AIRSPEED_MPS], parsed.airspeedMps)) return false;
  if (!parseFloatField(fields[AVN_FIELD_GPS_SPEED_MPS], parsed.gpsSpeedMps)) return false;
  if (!parseDoubleField(fields[AVN_FIELD_LATITUDE], parsed.latitude)) return false;
  if (!parseDoubleField(fields[AVN_FIELD_LONGITUDE], parsed.longitude)) return false;
  if (!parseFloatField(fields[AVN_FIELD_ROLL_DEG], parsed.rollDeg)) return false;
  if (!parseFloatField(fields[AVN_FIELD_PITCH_DEG], parsed.pitchDeg)) return false;
  if (!parseFloatField(fields[AVN_FIELD_YAW_DEG], parsed.yawDeg)) return false;
  if (!parseFloatField(fields[AVN_FIELD_VBAT], parsed.vbat)) return false;
  if (!parseInt16Field(fields[AVN_FIELD_BLE_POWER_W], parsed.blePowerW)) return false;
  if (!parseFloatField(fields[AVN_FIELD_BLE_CADENCE_RPM], parsed.bleCadenceRpm)) return false;
  if (!parseUint32Field(fields[AVN_FIELD_STATUS], parsed.status)) return false;
  
  parsed.packetValid = true; parsed.communicationOk = true; parsed.receivedAtMs = millis();
  output = parsed; return true;
}

void handleAvnPacket(const String& line) {
  gRxStats.linesReceived++; String body;
  if (!validateAvnPacket(line, body)) { gRxStats.checksumErrors++; return; }
  ReceivedAvionicsData received = gAvionics;
  if (!parseAvnBody(body, received)) { gRxStats.formatErrors++; return; }
  updateSequenceStatistics(received.seq);
  gAvionics = received; gLastValidPacketMs = millis(); gRxStats.validPackets++;
}

void processMainUart() {
  while (MainSerial.available() > 0) {
    char c = static_cast<char>(MainSerial.read());
    gRxStats.bytesReceived++;
    if (c == '\n') {
      if (gLineBuffer.length() > 0) handleAvnPacket(gLineBuffer);
      gLineBuffer = ""; continue;
    }
    if (c == '\r') continue;
    if (c == '$') { gLineBuffer = "$"; continue; }
    if (gLineBuffer.length() == 0) continue;
    if (gLineBuffer.length() >= AVN_MAX_LINE_LENGTH) {
      gLineBuffer = ""; gRxStats.overflowErrors++; continue;
    }
    gLineBuffer += c;
  }
}

void updateCommunicationStatus() {
  if (gLastValidPacketMs == 0) { gAvionics.communicationOk = false; return; }
  if (millis() - gLastValidPacketMs > AVN_TIMEOUT_MS) {
    gAvionics.communicationOk = false; gAvionics.packetValid = false;
  } else {
    gAvionics.communicationOk = true;
  }
}

// ============================================================
// 4. ディスプレイ・タッチパネル描画用関数
// ============================================================
void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p) {
  uint32_t w = (area->x2 - area->x1 + 1);
  uint32_t h = (area->y2 - area->y1 + 1);
  lcd.pushImageDMA(area->x1, area->y1, w, h,(lgfx::rgb565_t*)&color_p->full);
  
  lcd.waitDMA(); 
  
  lv_disp_flush_ready(disp);
}

void my_touchpad_read(lv_indev_drv_t *indev_driver, lv_indev_data_t *data) {
  if (touch_has_signal()) {
    if (touch_touched()) {
      data->state = LV_INDEV_STATE_PR;
      data->point.x = touch_last_x;
      data->point.y = touch_last_y;
    } else if (touch_released()) {
      data->state = LV_INDEV_STATE_REL;
    }
  } else {
    data->state = LV_INDEV_STATE_REL;
  }
  delay(15);
}

// ============================================================
// 7. 計器類を動かす関数（アニメーション廃止・超高速レスポンス版）
// ============================================================
void set_ALT_value(float value) {
    char buf[16]; snprintf(buf, sizeof(buf), "%.1f", value); lv_label_set_text(ui_ALTText, buf);
    const int P_UNIT = 90; const int Y_AT_ZERO = -672;
    int target_y = Y_AT_ZERO + (int)(value * P_UNIT);
    
    lv_obj_set_y(ui_ALTRulerPicture, target_y);
}

void set_AS_value(float value) {
    char buf[16]; snprintf(buf, sizeof(buf), "%.1f", value); lv_label_set_text(ui_ASText, buf);
    const int P_UNIT = 90; const int Y_AT_ZERO = -672;
    int target_y = Y_AT_ZERO + (int)(value * P_UNIT);
    
    lv_obj_set_y(ui_ASRulerPicture, target_y);
}

void set_attitude_value(float roll_deg, float pitch_deg) {
    const float PITCH_P_UNIT = 2.0; 
    int target_y = (int)(-pitch_deg * PITCH_P_UNIT);
    int target_angle = (int)(-roll_deg * 10.0);

    // 1. 位置と角度を直接セット
    lv_obj_set_y(ui_HorizonBG, target_y);
    lv_obj_set_style_transform_angle(ui_HorizonBG, target_angle, 0);

    // 2. 回転の軸（ピボット）を計器の真ん中に固定する
    // 画像が600pxなので中心は300。Yが移動した分だけ軸を逆方向にズラす
    int img_center = 300; 
    lv_obj_set_style_transform_pivot_x(ui_HorizonBG, img_center, 0);
    lv_obj_set_style_transform_pivot_y(ui_HorizonBG, img_center - target_y, 0);
}

void set_compass_angle(float yaw_deg) {
    int target_angle = (int)(-yaw_deg * 10.0);
    lv_img_set_angle(ui_CompassImage, target_angle);
}

// ============================================================
// UI更新用の記憶変数（フリーズ防止用）
// ============================================================
static float current_alt_value     = -999.0;
static float current_as_value      = -999.0;
static float current_compass_angle = -999.0;
static float current_pitch_value   = -999.0;
static float current_roll_value    = -999.0; 
static int16_t current_power_value = -999;     
static float current_cadence_value = -999.0;

// ============================================================
// 8. パネル更新関数 (Display Update Sample)
// ============================================================
void updatePanelDisplay() {
  if (gAvionics.communicationOk && gAvionics.packetValid) {
    
    // 1. 高度計 (ALT) - 超音波高度 (ultraAltM) を使用
    if (!isnan(gAvionics.ultraAltM) && gAvionics.ultraAltM != current_alt_value) {
      set_ALT_value(gAvionics.ultraAltM);
      current_alt_value = gAvionics.ultraAltM;
    }

    // 2. 速度計 (AS) - 対気速度 (airspeedMps) を使用
    if (!isnan(gAvionics.airspeedMps) && gAvionics.airspeedMps != current_as_value) {
      set_AS_value(gAvionics.airspeedMps);
      current_as_value = gAvionics.airspeedMps;
    }

    // 3. コンパス (Compass) - ヨー角 (yawDeg) を使用
    if (!isnan(gAvionics.yawDeg) && gAvionics.yawDeg != current_compass_angle) {
      set_compass_angle(gAvionics.yawDeg);
      current_compass_angle = gAvionics.yawDeg;
    }

    // 4. 姿勢指示器 (Pitch / Roll)
    if (!isnan(gAvionics.pitchDeg) && !isnan(gAvionics.rollDeg)) {
      if (gAvionics.pitchDeg != current_pitch_value || gAvionics.rollDeg != current_roll_value) {
        set_attitude_value(gAvionics.rollDeg, gAvionics.pitchDeg);
        current_pitch_value = gAvionics.pitchDeg;
        current_roll_value = gAvionics.rollDeg;
      }
    }

    // 5. パワー (Power)
    if (gAvionics.blePowerW != current_power_value) {
      char buf[16];
      snprintf(buf, sizeof(buf), "%d", gAvionics.blePowerW);
      lv_label_set_text(ui_PowerText, buf);
      current_power_value = gAvionics.blePowerW;
    }

  // 6. ケイデンス (Cadence)
    if (isnan(gAvionics.bleCadenceRpm)) {
      // 未接続時は「--」を表示
      if (current_cadence_value != -998.0) { // -998.0を未接続の目印にする
        lv_label_set_text(ui_CadenceText, "--");
        current_cadence_value = -998.0;
      }
    } else if (gAvionics.bleCadenceRpm != current_cadence_value) {
      char buf[16];
      snprintf(buf, sizeof(buf), "%.1f", gAvionics.bleCadenceRpm);
      lv_label_set_text(ui_CadenceText, buf);
      current_cadence_value = gAvionics.bleCadenceRpm;
    }
  } 
}

// ============================================================
// 5. 初期設定 (Setup)
// ============================================================
void setup() {
  Serial.begin(115200); 
  delay(1000); 
  Serial.println("=== プログラム起動開始 ===");

  // --- UART通信の初期化 ---
  MainSerial.begin(MAIN_UART_BAUD, SERIAL_8N1, MAIN_UART_RX_PIN, MAIN_UART_TX_PIN);

  Serial.println("1. ディスプレイ(LCD)の初期化中...");
  lcd.begin();
  lcd.fillScreen(TFT_BLACK);
  lcd.setTextSize(2);
  delay(200);

  Serial.println("2. LVGL(描画エンジン)の初期化中...");
  lv_init();

  Serial.println("3. タッチパネルの初期化中...");
  touch_init();

  screenWidth = lcd.width();
  screenHeight = lcd.height();
  lv_disp_draw_buf_init(&draw_buf, disp_draw_buf, NULL, screenWidth * screenHeight / 15);

  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = screenWidth;
  disp_drv.ver_res = screenHeight;
  disp_drv.flush_cb = my_disp_flush;
  disp_drv.draw_buf = &draw_buf;
  lv_disp_drv_register(&disp_drv);

  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = my_touchpad_read;
  lv_indev_drv_register(&indev_drv);

#ifdef TFT_BL
  Serial.println("4. バックライト点灯中...");
  ledcSetup(1, 300, 8);
  ledcAttachPin(TFT_BL, 1);
  ledcWrite(1, 255);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW); 
  delay(500);
  digitalWrite(TFT_BL, HIGH);
#endif  

  Serial.println("5. UI(SquareLine)の初期化中...");
  ui_init();
  
  initializeReceivedData();
  initializeReceiverStatistics();
  gLineBuffer.reserve(AVN_MAX_LINE_LENGTH);

  Serial.println("=== すべての初期化が成功しました！ ===");
}

// ============================================================
// Loop (統合完成版)
// ============================================================
void loop() {
  processMainUart();
  updateCommunicationStatus();

  // 受信データを元にUIを更新
  updatePanelDisplay();

  uint32_t nowMs = millis();
  if (nowMs - gLastDebugPrintMs >= DEBUG_PRINT_PERIOD_MS) {
    gLastDebugPrintMs = nowMs;
    // デバッグ情報を見たい場合は以下のコメントを外す
    // printReceivedData(); 
  }

  // LVGL環境必須の画面更新処理
  lv_timer_handler();
  delay(5);
}