

Hệ thống tưới cây tự động theo độ ẩm đất dùng ESP32

- Đo ẩm đất bằng 2 đầu dò điện dung qua ADS1115, đo nhiệt độ/độ ẩm không khí (SHT40) và ánh sáng (BH1750).
- Điều khiển bơm qua MOSFET (PWM khởi động mềm), đo dòng bơm bằng INA219 để phát hiện **chạy khô** và **kẹt bơm**.
- Tưới theo xung và ngấm (pulse & soak), có ngân sách nước theo ngày, khóa lỗi, chế độ cục bộ khi mất mạng.
- Ngưỡng thích nghi theo VPD và tự học độ lợi của bơm (lớp firmware).
- MQTT (telemetry, lệnh), OTA, log CSV trong bộ nhớ ESP32.

## Cấu trúc

```
lib/irr_core/     Lõi điều khiển bằng C thuần, thiết kế theo MISRA C:2012 (không phụ thuộc phần cứng)
platform/esp32/   Firmware Arduino/PlatformIO (C++), ngoài phạm vi MISRA
test/             Kiểm thử lõi trên máy tính
tools/misra/      Script kiểm tra MISRA bằng cppcheck
docs/misra/       Hồ sơ phạm vi và ngoại lệ MISRA
```

## Chạy kiểm thử lõi trên máy tính

```bash
make test      # kiểm thử đơn vị
make strict    # biên dịch với cảnh báo là lỗi
make misra     # cppcheck + MISRA addon (cần cài cppcheck)
```

## Nối dây

| Khối | Nối |
|---|---|
| I2C | SDA = GPIO21, SCL = GPIO22 (ADS1115 0x48, INA219 0x40, SHT40 0x44, BH1750 0x23) |
| Đầu dò ẩm đất | ADS1115 A0, A1 (qua lọc RC 1 kΩ + 100 nF) |
| Bơm | GPIO26 -> 220 Ω -> cổng MOSFET logic-level (kèm 10 kΩ xuống GND); diode flyback song song bơm |
| Đo dòng bơm | INA219 VIN+ / VIN- nối tiếp đường dương của bơm |
| Phao mực nước (tuỳ chọn) | GPIO27 <-> GND, đặt `USE_LEVEL = true` |

Chỉ dùng bơm điện áp thấp (5-12 V) trên breadboard. Không đưa điện 220 V lên breadboard.

## Lệnh MQTT (topic `irr/<DEVICE_ID>/cmd`)

```json
{"cmd":"water"}                              // tưới thử một xung
{"cmd":"clear"}                              // xóa lỗi đã khóa (dry_run, stall)
{"cmd":"cal","ch":0,"point":"dry"}           // hiệu chuẩn đầu dò 0, điểm khô
{"cmd":"cal","ch":0,"point":"wet"}           // hiệu chuẩn đầu dò 0, điểm ướt
{"cmd":"cal_pump"}                           // đo dòng định mức (bơm phải ngâm trong nước)
{"cmd":"cal_pump","force":true}              // chấp nhận dòng mới dù thấp hơn 60% định mức cũ
{"cmd":"set","low":35,"high":60,"kvpd":3}    // chỉnh ngưỡng (kvpd giới hạn 0-10)
{"cmd":"log","n":20}                         // gửi 20 dòng log CSV cuối (tối đa 50)
```

Telemetry: `irr/<DEVICE_ID>/telemetry` mỗi 10 giây, trạng thái: `irr/<DEVICE_ID>/status`,
phản hồi lệnh: `irr/<DEVICE_ID>/ack`, log: `irr/<DEVICE_ID>/log`.

## Cơ chế an toàn

- **Hiệu chuẩn đầu dò**: chỉ hợp lệ khi `dry - wet >= 2000` (đơn vị ADC). Đầu dò có hiệu chuẩn sai bị bỏ qua, không gây chia cho 0.
  Lệnh `cal` bị từ chối nếu đầu dò đang đọc lỗi; kết quả được báo trên topic `ack`.
- **Hai đầu dò lệch nhau > 25 %**: dùng giá trị ẩm hơn để tránh tưới thừa (thường là một đầu dò bị rút khỏi đất), telemetry báo `disagree`.
- **`cal_pump`**: từ chối khi không ở IDLE, phao báo hết nước, dòng < 50 mA, hoặc dòng < 60 % định mức cũ (trừ khi có `force`).
- **Thiếu INA219**: mặc định bơm bị khóa (`FAULT current_sensor`). Đặt `ALLOW_NO_CURRENT_SENSOR = true` trong `main.cpp` nếu chấp nhận chạy không có bảo vệ chạy khô.
- **Khởi động lại**: lỗi đã khóa (`dry_run`, `stall`, `current_sensor`) và thời gian đã bơm trong ngày được lưu NVS, không mất khi mất điện/OTA/watchdog. Dùng `{"cmd":"clear"}` để xóa lỗi.
- **Treo chương trình**: watchdog 8 s cho `loop()`; timer phần cứng tự cắt bơm nếu xung kéo dài quá `pulse + 1,5 s`.
- **MQTT/OTA**: điền `MQTT_USER`/`MQTT_PASS` trong `secrets.h` và bật xác thực trên broker. OTA tự tắt nếu `OTA_PASS` còn là mật khẩu mẫu.

## Trạng thái

Lõi C: biên dịch sạch với `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`, kiểm thử đơn vị đạt,
cppcheck MISRA addon không còn vi phạm ngoài ngoại lệ DEV-001.
Firmware ESP32: được kiểm chứng trên phần cứng.
Bản vá review tháng 12/2026 (nhánh `fix/review-2026-12`) đã kiểm chứng bằng biên dịch PlatformIO và kiểm thử lõi,
chưa chạy thử lại trên phần cứng.

