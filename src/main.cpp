#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <TinyGPS++.h>

// 1. PINOUT KHAI BÁO PHẦN CỨNG
#define LIDAR_RX_PIN    16
#define LIDAR_TX_PIN    17

#define GPS_RX_PIN      32
#define GPS_TX_PIN      33

#define LED_GREEN_PIN   25
#define LED_YELLOW_PIN  26
#define LED_RED_PIN     27
#define BUZZER_PIN      14

// 2. KHỞI TẠO ĐỐI TƯỢNG NGOẠI VI
HardwareSerial LidarSerial(2);
HardwareSerial GpsSerial(1);
TinyGPSPlus gps;
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// 3. CẤU TRÚC DỮ LIỆU ĐA NHÂN
enum AlertState { STATE_SAFE = 0, STATE_WARNING = 1, STATE_DANGER = 2 };

struct SystemTelemetry {
  float distance_m;
  float speed_kmh;
  float safe_dist_m;
  uint16_t strength;
  AlertState alert_level;
};

SystemTelemetry telemetry = {9.99, 0.0, 0.80, 0, STATE_SAFE};
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

// Lọc trung vị 3 mẫu (Moving Median 3-point)
uint16_t medianFilter3(uint16_t a, uint16_t b, uint16_t c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// Cấu hình GPS NEO-7M tần số 10Hz qua chuỗi UBX-CFG-RATE
void setGpsRate10Hz() {
  const uint8_t ubx10Hz[] = {
    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 
    0x64, 0x00, 0x01, 0x00, 0x01, 0x00, 
    0x7A, 0x12
  };
  GpsSerial.write(ubx10Hz, sizeof(ubx10Hz));
}

// ================= TASK CORE 1: ĐO ĐẠC & RA QUYẾT ĐỊNH CẢNH BÁO =================
void TaskSafetyCore1(void *pvParameters) {
  uint16_t distHist[3] = {1000, 1000, 1000};
  uint8_t histIdx = 0;

  float currentDist = 9.99;
  float currentSpeed = 0.0;
  uint16_t currentStrength = 0;

  unsigned long lastBlinkTime = 0;
  bool toggleState = false;

  for (;;) {
    // A. Giải mã gói tin GPS NEO-7M
    while (GpsSerial.available() > 0) {
      if (gps.encode(GpsSerial.read())) {
        if (gps.speed.isValid() && gps.speed.age() < 1500) {
          currentSpeed = gps.speed.kmph();
          if (currentSpeed < 3.0) currentSpeed = 0.0; // Deadband lọc trôi tĩnh
        }
      }
    }

    // B. Giải mã 9-byte khung truyền từ LiDAR TFmini-Plus
    while (LidarSerial.available() >= 9) {
      if (LidarSerial.read() == 0x59) {
        if (LidarSerial.peek() == 0x59) {
          LidarSerial.read();
          uint8_t buf[7];
          LidarSerial.readBytes(buf, 7);

          uint8_t checksum = 0x59 + 0x59;
          for (int i = 0; i < 6; i++) checksum += buf[i];

          if (checksum == buf[6]) {
            uint16_t rawCm = buf[0] + (buf[1] << 8);
            uint16_t str   = buf[2] + (buf[3] << 8);

            if (str >= 100 && rawCm > 0 && rawCm <= 1200) {
              distHist[histIdx] = rawCm;
              histIdx = (histIdx + 1) % 3;
              uint16_t filteredCm = medianFilter3(distHist[0], distHist[1], distHist[2]);
              currentDist = filteredCm / 100.0f;
              currentStrength = str;
            }
          }
        }
      }
    }

    // C. Tính ngưỡng an toàn động: D_safe = v(m/s) * 1.0s + 1.5m
    float speedMs = currentSpeed / 3.6f;
    float dSafe = (currentSpeed == 0.0f) ? 0.80f : (speedMs * 1.0f + 1.50f);

    // D. Phân vùng logic cảnh báo
    AlertState state;
    if (currentDist > dSafe) {
      state = STATE_SAFE;
    } else if (currentDist > (0.6f * dSafe)) {
      state = STATE_WARNING;
    } else {
      state = STATE_DANGER;
    }

    // E. Điều khiển Còi 5V và LED giao thông theo thời gian thực (Non-blocking)
    unsigned long now = millis();
    if (state == STATE_SAFE) {
      digitalWrite(LED_GREEN_PIN, HIGH);
      digitalWrite(LED_YELLOW_PIN, LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
    } 
    else if (state == STATE_WARNING) {
      if (now - lastBlinkTime >= 250) { // Chớp 2Hz
        lastBlinkTime = now;
        toggleState = !toggleState;
      }
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_YELLOW_PIN, toggleState ? HIGH : LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, toggleState ? HIGH : LOW);
    } 
    else { // STATE_DANGER
      if (now - lastBlinkTime >= 50) { // Chớp 10Hz
        lastBlinkTime = now;
        toggleState = !toggleState;
      }
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_YELLOW_PIN, LOW);
      digitalWrite(LED_RED_PIN, toggleState ? HIGH : LOW);
      digitalWrite(BUZZER_PIN, HIGH); // Còi hú khẩn cấp
    }

    // F. Ghi dữ liệu vào Telemetry chia sẻ sang Core 0
    portENTER_CRITICAL(&telemetryMux);
    telemetry.distance_m   = currentDist;
    telemetry.speed_kmh    = currentSpeed;
    telemetry.safe_dist_m  = dSafe;
    telemetry.strength     = currentStrength;
    telemetry.alert_level  = state;
    portEXIT_CRITICAL(&telemetryMux);

    vTaskDelay(pdMS_TO_TICKS(5)); // Chu kỳ quét Core 1 = 5ms (200Hz)
  }
}

// ================= TASK CORE 0: HIỂN THỊ MÀN HÌNH OLED =================
void TaskDisplayIoTCore0(void *pvParameters) {
  u8g2.begin();

  for (;;) {
    SystemTelemetry localData;
    portENTER_CRITICAL(&telemetryMux);
    localData = telemetry;
    portEXIT_CRITICAL(&telemetryMux);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 10, "ADAS FCW - ESP32 V1");
    u8g2.drawHLine(0, 13, 128);

    char buf[32];
    snprintf(buf, sizeof(buf), "V_gps : %4.1f km/h", localData.speed_kmh);
    u8g2.drawStr(0, 27, buf);

    snprintf(buf, sizeof(buf), "D_act : %4.2f m", localData.distance_m);
    u8g2.drawStr(0, 40, buf);

    snprintf(buf, sizeof(buf), "D_safe: %4.2f m", localData.safe_dist_m);
    u8g2.drawStr(0, 52, buf);

    u8g2.setFont(u8g2_font_6x13B_tf);
    if (localData.alert_level == STATE_SAFE) {
      u8g2.drawStr(16, 64, "[ AN TOAN ]");
    } else if (localData.alert_level == STATE_WARNING) {
      u8g2.drawStr(12, 64, "! CANH BAO !");
    } else {
      u8g2.drawStr(4, 64, "!! NGUY HIEM !!");
    }
    u8g2.sendBuffer();

    vTaskDelay(pdMS_TO_TICKS(100)); // Tần số làm tươi OLED = 10Hz
  }
}

// ================= SETUP HỆ THỐNG =================
void setup() {
  Serial.begin(115200);

  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  LidarSerial.begin(115200, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
  GpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(200);
  setGpsRate10Hz();

  Wire.begin(21, 22);

  // Khởi chạy 2 tác vụ trên 2 nhân riêng biệt
  xTaskCreatePinnedToCore(TaskSafetyCore1, "SafetyCore1", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(TaskDisplayIoTCore0, "DisplayCore0", 4096, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelete(NULL); // Hủy vòng lặp mặc định
}