# Hệ thống giám sát và cảnh báo khoảng cách an toàn giữa các phương tiện (ADAS / FCW)

Mô hình cảnh báo va chạm phía trước cho xe máy trong đô thị (20 – 40 km/h) sử dụng **ESP32 (FreeRTOS 2 nhân)**, cảm biến **LiDAR TFmini-Plus**, **GPS NEO-7M (10 Hz)**, màn hình **OLED 128×64**, cụm **3 LED + còi MOSFET LR7843** và giám sát qua **Blynk IoT**.

- **Đề tài:** Đồ án ngành Kỹ thuật Máy tính – Trường ĐH Công nghệ, ĐHQGHN (2026)
- **GVHD:** TS. Nguyễn Văn Thắng
- **SVTH:** Nguyễn Trung Hiếu (23020809) · Nguyễn Văn Hà (23020805)

## Tính năng chính

- Đo khoảng cách tốc độ cao bằng LiDAR **TFmini-Plus** (0,1 – 12 m, góc chiếu 3,6°, 100 Hz), lọc khung `0x59 0x59` / checksum / `Strength` và khử nhiễu rung bằng lọc trung vị 3 mẫu.
- Cập nhật vận tốc qua **GPS NEO-7M** (cấu hình lệnh UBX 10 Hz, tắt `$GPGSV`, lọc trôi `< 3 km/h`).
- Xử lý song song **FreeRTOS**: **Core 1** (chu kỳ 5 ms) đọc cảm biến và kích cảnh báo tức thời; **Core 0** hiển thị OLED (80 ms) và đẩy Blynk (250 ms), đồng bộ bằng `portMUX_TYPE`.
- **Chế độ Offline độc lập** khi mất Wi-Fi/Blynk và **Delta Filtering** để tiết kiệm bản tin IoT.

## Đấu nối phần cứng (Pinout)

| Ngoại vi | Giao tiếp | Chân ngoại vi | Chân ESP32 | Nguồn |
| :--- | :--- | :--- | :--- | :--- |
| LiDAR TFmini-Plus | UART2 (115200 bps) | TX / RX | GPIO 16 / GPIO 17 | 5 V – GND |
| GPS NEO-7M | UART1 (9600 bps) | TX / RX | GPIO 32 / GPIO 33 | 3.3 V hoặc 5 V – GND |
| OLED 128×64 | I2C | SDA / SCL | GPIO 21 / GPIO 22 | 3.3 V – GND |
| Module 3 LED (G / Y / R) | Digital Out | G / Y / R / GND | GPIO 25 / 26 / 27 / GND | 3.3 V logic |
| MOSFET LR7843 (Còi) | Digital Out | PWM / GND | GPIO 14 / GND | Cách ly quang (5 V hoặc 9–12 V) |

> **Lưu ý:** Phía công suất LR7843 nối `+(V+)` với dương nguồn & chân `(+)` còi, `LOAD` với chân `(-)` còi, `-(V-)` với âm nguồn còi. Nguyên mẫu cấp nguồn di động bằng pin sạc dự phòng **5 V DC**.

## Ngưỡng khoảng cách an toàn & mức cảnh báo

$$d_{\text{safe}} = \begin{cases} 0.80\text{ m}, & v = 0\text{ km/h} \\ \dfrac{v_{\text{km/h}}}{3.6} \cdot 1.0 + 1.50\text{ m}, & v > 0\text{ km/h} \end{cases}$$

| Trạng thái | Điều kiện | LED | Còi | Blynk (`V3`) |
| :--- | :--- | :--- | :--- | :--- |
| An toàn | $d_{\text{act}} > d_{\text{safe}}$ | Xanh sáng liên tục | Tắt | `AN TOAN` |
| Cảnh báo cự ly | $0.6 \cdot d_{\text{safe}} < d_{\text{act}} \le d_{\text{safe}}$ | Vàng nháy 250 ms | Ngắt quãng 250 ms | `CANH BAO CU LY!` |
| Nguy hiểm | $d_{\text{act}} \le 0.6 \cdot d_{\text{safe}}$ | Đỏ nháy 50 ms | Kêu liên tục | `NGUY HIEM VA CHAM!` |

## Cấu hình Blynk (Datastreams)

| Pin | Thông số | Kiểu | Đơn vị | Dải giá trị |
| :---: | :--- | :---: | :---: | :---: |
| `V0` | Tốc độ GPS | Double | `km/h` | `0 – 80` |
| `V1` | Khoảng cách LiDAR | Double | `m` | `0 – 12` |
| `V2` | Ngưỡng an toàn `d_safe` | Double | `m` | `0 – 15` |
| `V3` | Trạng thái cảnh báo | String | — | Chuỗi ký tự |

## Cài đặt & nạp firmware

1. Mở dự án bằng **VS Code + PlatformIO** (thư viện `U8g2`, `TinyGPSPlus`, `Blynk` khai báo sẵn trong `platformio.ini`).
2. Điền thông tin riêng trong [`src/main.cpp`](src/main.cpp):
   - `BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME`, `BLYNK_AUTH_TOKEN`
   - `WIFI_SSID`, `WIFI_PASSWORD` *(Wi-Fi 2,4 GHz; chờ kết nối tối đa 10 s rồi tự chạy Offline nếu không có mạng)*
3. Mặc định dùng OLED 1.3" (`SH1106`). Nếu dùng OLED 0.96" (`SSD1306`), đổi dòng khởi tạo `u8g2` sang `U8G2_SSD1306_128X64_NONAME_F_HW_I2C`.
4. Biên dịch và nạp:
   ```bash
   pio run --target upload
   pio device monitor -b 115200
   ```

## Kết quả chính

- Độ trễ cảnh báo tại chỗ **30 – 50 ms** (≈ 0,25 – 0,42 m ở 30 km/h); sai số kiểm chuẩn LiDAR trong nhà **0,00 – 0,05 m**.
- Khi đo tĩnh, **Delta Filtering** giảm lưu lượng Blynk xuống **0 bản tin/giây**.
- Thử nghiệm thực tế ngoài đường trên xe máy chuyển chính xác qua đủ 3 trạng thái, hoạt động ổn định trước rung động.
- *Giới hạn:* tầm đo tối đa 12 m (giảm còn ~5 – 7 m khi nắng gắt/mưa lớn/vật tối màu) và chưa phân loại đối tượng.

## Tài nguyên

- **Mã nguồn:** https://github.com/hiuhiu05/Project_Iot.git
- **Video minh chứng:** https://drive.google.com/drive/folders/1C1Ta0Sm3JPVYr47aX6oVIsYcIGuZiZks?usp=sharing
