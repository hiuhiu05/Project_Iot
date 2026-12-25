// ================= 1. THÔNG SỐ BLYNK (PHẢI ĐẶT TRÊN CÙNG) =================
// Nếu bạn vừa tạo tài khoản Blynk Free mới (do tài khoản cũ hết hạn mức đến 17/12),
// hãy thay lại đúng 3 dòng bên dưới theo Device Info của tài khoản mới.
#define BLYNK_TEMPLATE_ID   "TMPL6N0eS1ii3"
#define BLYNK_TEMPLATE_NAME "ADAS XE MAY"
#define BLYNK_AUTH_TOKEN    "0lrmleDlG-_vLv-kk8Ye6b4A2z5dIG2R"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <U8g2lib.h>
#include <TinyGPS++.h>
#include <math.h>

// ================= 2. THÔNG TIN WI-FI =================
// Điền tên và mật khẩu Wi-Fi / Hotspot 2.4GHz đã kết nối ổn định trên ESP32 mới
const char* WIFI_SSID     = "thiuthiu";
const char* WIFI_PASSWORD = "77777777";

// ================= 3. ĐỊNH NGHĨA CHÂN PHẦN CỨNG (PINOUT) =================
#define LIDAR_RX_PIN    16  // Nối với TX của LiDAR TFmini-Plus
#define LIDAR_TX_PIN    17  // Nối với RX của LiDAR TFmini-Plus

#define GPS_RX_PIN      32  // Nối với TX của GPS NEO-7M
#define GPS_TX_PIN      33  // Nối với RX của GPS NEO-7M

#define I2C_SDA_PIN     21  // Nối với SDA của OLED
#define I2C_SCL_PIN     22  // Nối với SCL của OLED

#define LED_GREEN_PIN   25
#define LED_YELLOW_PIN  26
#define LED_RED_PIN     27
#define BUZZER_PIN      14

// ================= 4. KHỞI TẠO NGOẠI VI =================
HardwareSerial LidarSerial(2);
HardwareSerial GpsSerial(1);
TinyGPSPlus gps;

// Mặc định cho OLED 1.3 inch (SH1106).
// Nếu dùng OLED 0.96 inch (SSD1306), đổi dòng dưới thành:
// U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ================= 5. DỮ LIỆU ĐỒNG BỘ GIỮA 2 NHÂN =================
enum AlertState {
  STATE_SAFE    = 0,
  STATE_WARNING = 1,
  STATE_DANGER  = 2
};

struct SystemTelemetry {
  float      distance_m;
  float      speed_kmh;
  float      safe_dist_m;
  uint16_t   strength;
  uint32_t   satellites;
  bool       lidar_alive;
  AlertState alert_level;
};

volatile SystemTelemetry telemetry = {12.00f, 0.0f, 0.80f, 0, 0, false, STATE_SAFE};
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

// Bộ lọc trung vị 3 mẫu khử nhiễu rung khi đi xe máy
uint16_t medianFilter3(uint16_t a, uint16_t b, uint16_t c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// Cấu hình GPS NEO-7M: tắt bản tin GSV dư thừa và tăng tốc độ cập nhật 10Hz
void configureGPS10Hz() {
  const uint8_t disableGSV[] = {
    0xB5, 0x62, 0x06, 0x01, 0x08, 0x00,
    0xF0, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x38
  };
  const uint8_t rate10Hz[] = {
    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
    0x64, 0x00, 0x01, 0x00, 0x01, 0x00,
    0x7A, 0x12
  };
  GpsSerial.write(disableGSV, sizeof(disableGSV));
  delay(50);
  GpsSerial.write(rate10Hz, sizeof(rate10Hz));
}

// ================= 6. CORE 1: ĐỌC CẢM BIẾN & CẢNH BÁO TỨC THÌ =================
void TaskSafetyCore1(void *pvParameters) {
  uint16_t distHistMm[3] = {12000, 12000, 12000};
  uint8_t  histIdx       = 0;

  float         currentDistM    = 12.00f;
  float         currentSpeedKmh = 0.0f;
  uint16_t      currentStrength = 0;
  uint32_t      currentSats     = 0;
  uint32_t      lidarFrames     = 0;
  unsigned long lastLidarMs     = 0;

  unsigned long lastBlinkTime   = 0;
  bool          toggleState     = false;

  for (;;) {
    // --- 1. Đọc dữ liệu GPS NEO-7M ---
    while (GpsSerial.available() > 0) {
      if (gps.encode(GpsSerial.read())) {
        if (gps.satellites.isValid()) {
          currentSats = gps.satellites.value();
        }
        if (gps.speed.isValid() && gps.speed.age() < 1500) {
          currentSpeedKmh = gps.speed.kmph();
          if (currentSpeedKmh < 3.0f) currentSpeedKmh = 0.0f; // Lọc trôi tốc độ khi dừng xe
        }
      }
    }
    if (gps.speed.age() > 3000) {
      currentSpeedKmh = 0.0f;
    }

    // --- 2. Đọc dữ liệu LiDAR TFmini-Plus (chế độ xuất mm) ---
    while (LidarSerial.available() >= 9) {
      if (LidarSerial.read() == 0x59 && LidarSerial.peek() == 0x59) {
        LidarSerial.read();
        uint8_t buf[7];
        if (LidarSerial.readBytes(buf, 7) == 7) {
          uint8_t checksum = 0x59 + 0x59;
          for (int i = 0; i < 6; i++) checksum += buf[i];

          if (checksum == buf[6]) {
            uint16_t rawMm = buf[0] + (buf[1] << 8);
            uint16_t str   = buf[2] + (buf[3] << 8);

            // Ghi nhận cảm biến đang hoạt động
            lidarFrames++;
            lastLidarMs = millis();

            if (str >= 100 && str != 65535 && rawMm > 0 && rawMm <= 12000) {
              // Có vật cản hợp lệ trong dải 0.1m - 12m
              distHistMm[histIdx] = rawMm;
              histIdx = (histIdx + 1) % 3;
              uint16_t filteredMm = medianFilter3(distHistMm[0], distHistMm[1], distHistMm[2]);
              currentDistM    = filteredMm / 1000.0f; // Quy đổi mm -> m
              currentStrength = str;
            } else if (rawMm == 0 || str < 100) {
              // Đường phía trước thoáng (ngoài tầm đo 12m) -> trả dần về 12.00m
              distHistMm[histIdx] = 12000;
              histIdx = (histIdx + 1) % 3;
              uint16_t filteredMm = medianFilter3(distHistMm[0], distHistMm[1], distHistMm[2]);
              currentDistM    = filteredMm / 1000.0f;
              currentStrength = str;
            }
          }
        }
      }
    }

    unsigned long now = millis();
    bool lidarAlive = (lidarFrames > 0) && (now - lastLidarMs < 1500);

    // --- 3. Tính khoảng cách an toàn dSafe và phân mức cảnh báo ---
    float speedMs = currentSpeedKmh / 3.6f;
    float dSafe   = (currentSpeedKmh == 0.0f) ? 0.80f : (speedMs * 1.0f + 1.50f);

    AlertState state = STATE_SAFE;
    if (lidarAlive) {
      if (currentDistM <= 0.6f * dSafe) {
        state = STATE_DANGER;
      } else if (currentDistM <= dSafe) {
        state = STATE_WARNING;
      } else {
        state = STATE_SAFE;
      }
    }

    // --- 4. Điều khiển LED & Còi cảnh báo tức thì ---
    if (!lidarAlive || state == STATE_SAFE) {
      digitalWrite(LED_GREEN_PIN, HIGH);
      digitalWrite(LED_YELLOW_PIN, LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
    } else if (state == STATE_WARNING) {
      if (now - lastBlinkTime >= 250) {
        lastBlinkTime = now;
        toggleState = !toggleState;
      }
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_YELLOW_PIN, toggleState ? HIGH : LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, toggleState ? HIGH : LOW);
    } else { // STATE_DANGER
      if (now - lastBlinkTime >= 50) {
        lastBlinkTime = now;
        toggleState = !toggleState;
      }
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_YELLOW_PIN, LOW);
      digitalWrite(LED_RED_PIN, toggleState ? HIGH : LOW);
      digitalWrite(BUZZER_PIN, HIGH);
    }

    // --- 5. Ghi dữ liệu an toàn sang cấu trúc dùng chung ---
    portENTER_CRITICAL(&telemetryMux);
    telemetry.distance_m  = currentDistM;
    telemetry.speed_kmh   = currentSpeedKmh;
    telemetry.safe_dist_m = dSafe;
    telemetry.strength    = currentStrength;
    telemetry.satellites  = currentSats;
    telemetry.lidar_alive = lidarAlive;
    telemetry.alert_level = state;
    portEXIT_CRITICAL(&telemetryMux);

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ================= 7. CORE 0: HIỂN THỊ OLED & ĐẨY BLYNK TỐI ƯU =================
void TaskDisplayIoTCore0(void *pvParameters) {
  unsigned long lastBlynkReconnect = 0;
  unsigned long lastBlynkPush      = 0;

  // Lưu giá trị lần gửi gần nhất để chỉ đẩy khi thay đổi (tiết kiệm hạn mức 100k bản tin)
  float lastSentSpeed = -1.0f;
  float lastSentDist  = -1.0f;
  float lastSentSafe  = -1.0f;
  int   lastSentState = -1;

  for (;;) {
    SystemTelemetry localData;
    portENTER_CRITICAL(&telemetryMux);
    localData.distance_m  = telemetry.distance_m;
    localData.speed_kmh   = telemetry.speed_kmh;
    localData.safe_dist_m = telemetry.safe_dist_m;
    localData.strength    = telemetry.strength;
    localData.satellites  = telemetry.satellites;
    localData.lidar_alive = telemetry.lidar_alive;
    localData.alert_level = telemetry.alert_level;
    portEXIT_CRITICAL(&telemetryMux);

    unsigned long now = millis();
    bool wifiOnline  = (WiFi.status() == WL_CONNECTED);
    bool blynkOnline = Blynk.connected();

    // --- 1. Quản lý kết nối và đẩy dữ liệu lên Blynk (chu kỳ 250ms) ---
    if (wifiOnline) {
      if (!blynkOnline) {
        // Reset mốc gửi để đẩy đủ dữ liệu ngay khi vừa kết nối lại
        lastSentSpeed = -1.0f;
        lastSentDist  = -1.0f;
        lastSentSafe  = -1.0f;
        lastSentState = -1;

        if (now - lastBlynkReconnect >= 10000) {
          lastBlynkReconnect = now;
          Serial.printf("[BLYNK] Dang ket noi lai (RSSI: %d dBm)...\n", WiFi.RSSI());
          Blynk.connect(2000);
          blynkOnline = Blynk.connected();
        }
      } else {
        Blynk.run();

        if (now - lastBlynkPush >= 250) {
          lastBlynkPush = now;
          int sentCount = 0;

          if (fabs(localData.speed_kmh - lastSentSpeed) >= 0.5f) {
            Blynk.virtualWrite(V0, localData.speed_kmh);
            lastSentSpeed = localData.speed_kmh;
            sentCount++;
          }

          if (localData.lidar_alive && fabs(localData.distance_m - lastSentDist) >= 0.02f) {
            Blynk.virtualWrite(V1, localData.distance_m); // Đơn vị mét (m)
            lastSentDist = localData.distance_m;
            sentCount++;
          }

          if (fabs(localData.safe_dist_m - lastSentSafe) >= 0.02f) {
            Blynk.virtualWrite(V2, localData.safe_dist_m);
            lastSentSafe = localData.safe_dist_m;
            sentCount++;
          }

          int stateCode = (int)localData.alert_level;
          if (stateCode != lastSentState) {
            const char* statusText = "AN TOAN";
            if (localData.alert_level == STATE_WARNING) {
              statusText = "CANH BAO CU LY!";
            } else if (localData.alert_level == STATE_DANGER) {
              statusText = "NGUY HIEM VA CHAM!";
            }
            Blynk.virtualWrite(V3, statusText);
            lastSentState = stateCode;
            sentCount++;
          }

          if (sentCount > 0) {
            Serial.printf("[BLYNK +%d msg] V0=%.1f km/h (Sat:%lu) | V1=%.2f m (Str:%u, LiDAR:%s) | V2=%.2f m\n",
                          sentCount, localData.speed_kmh, localData.satellites,
                          localData.distance_m, localData.strength,
                          localData.lidar_alive ? "OK" : "NO_DATA",
                          localData.safe_dist_m);
          }
        }
      }
    }

    // --- 2. Cập nhật màn hình OLED ---
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 10, "ADAS FCW");

    if (!wifiOnline) {
      u8g2.drawStr(72, 10, "[WiFi:--]");
    } else if (!blynkOnline) {
      u8g2.drawStr(72, 10, "[WiFi:OK]");
    } else {
      u8g2.drawStr(66, 10, "[Blynk:OK]");
    }
    u8g2.drawHLine(0, 13, 128);

    char buf[32];
    snprintf(buf, sizeof(buf), "V_gps : %4.1f km/h", localData.speed_kmh);
    u8g2.drawStr(0, 27, buf);

    if (localData.lidar_alive) {
      snprintf(buf, sizeof(buf), "D_act : %4.2f m", localData.distance_m);
    } else {
      snprintf(buf, sizeof(buf), "D_act : --.-- m");
    }
    u8g2.drawStr(0, 39, buf);

    snprintf(buf, sizeof(buf), "D_safe: %4.2f m", localData.safe_dist_m);
    u8g2.drawStr(0, 51, buf);

    u8g2.setFont(u8g2_font_6x13B_tf);
    if (!localData.lidar_alive) {
      u8g2.drawStr(16, 64, "[ MAT LIDAR ]");
    } else if (localData.alert_level == STATE_SAFE) {
      u8g2.drawStr(22, 64, "[ AN TOAN ]");
    } else if (localData.alert_level == STATE_WARNING) {
      u8g2.drawStr(18, 64, "! CANH BAO !");
    } else {
      u8g2.drawStr(10, 64, "!! NGUY HIEM !!");
    }
    u8g2.sendBuffer();

    vTaskDelay(pdMS_TO_TICKS(80));
  }
}

// ================= 8. KHỞI ĐỘNG HỆ THỐNG =================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(LED_GREEN_PIN, HIGH);
  digitalWrite(LED_YELLOW_PIN, LOW);
  digitalWrite(LED_RED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // 1. Khởi tạo OLED hiển thị trạng thái kết nối
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  u8g2.begin();
  u8g2.setContrast(255);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(4, 24, "ADAS XE MAY");
  u8g2.drawStr(4, 42, "Dang ket noi WiFi...");
  u8g2.sendBuffer();

  // 2. Kết nối Wi-Fi & Blynk trước khi bật tải cảm biến
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("\n[WIFI] Dang ket noi '%s' ", WIFI_SSID);
  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) { // Chờ tối đa 10 giây
    delay(500);
    Serial.print(".");
    retry++;
  }

  Blynk.config(BLYNK_AUTH_TOKEN, "blynk.cloud", 80);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WIFI OK] IP: %s | RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
    Blynk.connect(3000);
  } else {
    Serial.println("\n[WIFI] Chua ket noi duoc, chuyen sang che do chay Offline (tu dong thu lai)...");
  }

  // 3. Khởi động UART cho LiDAR TFmini-Plus và GPS NEO-7M
  LidarSerial.begin(115200, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
  GpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(200);
  configureGPS10Hz();

  // 4. Tạo 2 tiến trình song song trên 2 nhân ESP32
  xTaskCreatePinnedToCore(TaskSafetyCore1, "SafetyCore1", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(TaskDisplayIoTCore0, "DisplayIoTCore0", 8192, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelete(NULL);
}