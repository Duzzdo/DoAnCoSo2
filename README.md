# Hệ thống Cảnh báo và Phòng chống Cháy sử dụng ESP32 (IoT)

> **Đồ án Cơ sở 2** — Thiết kế và chế tạo mô hình hệ thống cảnh báo và phòng chống cháy sử dụng vi điều khiển ESP32 kết hợp nền tảng IoT Blynk.

| Thông tin | Chi tiết |
| :--- | :--- |
| **Trường** | Trường Đại học Công nghệ Thông tin và Truyền thông Việt - Hàn (VKU) |
| **Khoa** | Khoa Kỹ thuật Máy tính và Điện tử |
| **Ngành** | Công nghệ Kỹ thuật Máy tính – Chuyên ngành Kỹ thuật Phần mềm Ô tô (Lớp 25AS) |
| **Sinh viên thực hiện** | Nguyễn Du Học, Đỗ Xuân Anh Đức |
| **Giảng viên hướng dẫn** | TS. Nguyễn Vũ Anh Quang |
| **Thời gian** | Tháng 12/2026 |

---

## Mục lục

- [Giới thiệu](#giới-thiệu)
- [Tính năng nổi bật](#tính-năng-nổi-bật)
- [Kiến trúc & Cơ chế hoạt động](#kiến-trúc--cơ-chế-hoạt-động)
- [Phần cứng & Sơ đồ đấu nối](#phần-cứng--sơ-đồ-đấu-nối)
- [Cấu hình Blynk IoT](#cấu-hình-blynk-iot)
- [Hướng dẫn cài đặt & Nạp code](#hướng-dẫn-cài-đặt--nạp-code)
- [Hình ảnh mô hình & Video demo](#hình-ảnh-mô-hình--video-demo)
- [Cấu trúc thư mục](#cấu-trúc-thư-mục)
- [Lưu ý an toàn](#lưu-ý-an-toàn)

---

## Giới thiệu

Hỏa hoạn trong nhà ở thường bắt nguồn từ rò rỉ khí gas (LPG), khói, nhiệt độ tăng cao bất thường hoặc ngọn lửa nhưng không được phát hiện sớm. Đề tài xây dựng một **mô hình nhà mini tích hợp hệ thống cảnh báo và phòng chống cháy tự động** dựa trên vi điều khiển **ESP32**, thực hiện trọn vẹn chu trình **Cảm biến → Xử lý → Cảnh báo → Chấp hành → Giám sát từ xa (IoT)**.

Hệ thống có khả năng phát hiện sớm khí gas/khói, ngọn lửa và nhiệt độ cao; tự động cảnh báo tại chỗ qua đèn LED, còi buzzer và màn hình LCD 16x2; tự động kích hoạt quạt thông gió, bơm phun sương dập lửa ban đầu và servo mở cửa thoát hiểm; đồng thời gửi dữ liệu và thông báo đẩy về điện thoại/web qua nền tảng **Blynk**.

---

## Tính năng nổi bật

- **Giám sát đa cảm biến thời gian thực**: Kết hợp cảm biến khí gas/khói **MQ-2**, cảm biến ngọn lửa hồng ngoại (**YG1006 / LM393**) và cảm biến nhiệt độ – độ ẩm **DHT22**.
- **Xử lý tín hiệu chống nhiễu & chống báo giả**:
  - Lọc 2 tầng cho MQ-2: lấy trung bình 16 mẫu ADC mỗi 200 ms kết hợp bộ lọc làm mượt hàm mũ ($\alpha = 0{,}25$).
  - Tự động hiệu chuẩn mức nền (*baseline*) sau khi MQ-2 làm nóng ổn định (120–180 giây), tự đặt ngưỡng cảnh báo (`mức nền + 400`) và ngưỡng nguy hiểm (`ngưỡng cảnh báo + 800`).
  - Xác nhận ngọn lửa liên tục 300 ms, giữ trạng thái báo động và áp dụng độ trễ (*hysteresis*) tránh nhấp nháy.
- **Lập trình không chặn (*Non-blocking*)**: Toàn bộ vòng lặp chính dùng `millis()`, đảm bảo đọc cảm biến, điều khiển cơ cấu chấp hành, chạy chữ LCD và đồng bộ IoT diễn ra mượt mà song song.
- **Xử lý sự cố tự động & Bảo vệ thiết bị**:
  - Bật quạt thông gió, mở cửa thoát hiểm bằng servo và kích hoạt bơm phun sương khi cháy.
  - Tự động ngắt bảo vệ bơm sau tối đa **60 giây** chạy liên tục.
- **Giám sát & Điều khiển từ xa qua Blynk IoT**:
  - Theo dõi thông số thời gian thực trên Web và Mobile App, nhận thông báo đẩy khi có khí gas (`gas_alert`) hoặc cháy (`fire_alert`), có chống lặp và tự động gửi bù nếu mất mạng dưới 5 phút.
  - Hỗ trợ 2 chế độ **Auto / Manual**: ở trạng thái nguy hiểm (Gas nguy hiểm hoặc Cháy), hệ thống luôn ưu tiên tự động xử lý; khi mất kết nối WiFi/Blynk, hệ thống tự quay về **Auto** và hoạt động độc lập tại chỗ.

---

## Kiến trúc & Cơ chế hoạt động

Logic điều khiển được thiết kế theo **Máy trạng thái hữu hạn (FSM)** gồm 4 trạng thái với thứ tự ưu tiên: **Cháy > Gas nguy hiểm > Cảnh báo > Bình thường**.

| Trạng thái | Điều kiện kích hoạt | LED & Còi báo động | Cơ cấu chấp hành | Hiển thị LCD (Dòng 2) |
| :--- | :--- | :--- | :--- | :--- |
| **Bình thường** | Không có lửa, gas & nhiệt độ dưới ngưỡng | Tắt | Quạt tắt, bơm tắt, cửa đóng | `HT binh thuong` |
| **Cảnh báo** | Gas $\ge$ ngưỡng cảnh báo **hoặc** Nhiệt độ $\ge 40^\circ\text{C}$ (tắt khi $< 38^\circ\text{C}$) | LED nháy chậm; Còi bíp đôi (gas) / bíp đơn (nhiệt độ) | Bật quạt thông gió | `Phat hien co khi gas` / `CANH BAO! NHIET DO NHA TANG CAO` |
| **Gas nguy hiểm** | Gas $\ge$ ngưỡng nguy hiểm | LED nháy nhanh; Còi kêu liên tục | Bật quạt + Servo mở cửa thoát hiểm | `Phat hien khi gas nguy hiem` |
| **Cháy** | Cảm biến lửa xác nhận có lửa ($\ge 300\text{ ms}$) | LED sáng liên tục; Còi kêu liên tục | Bật bơm phun sương (tối đa 60s) + Bật quạt + Mở cửa thoát hiểm | `Chay! Chay! Kich hoat che do bao ve` |

---

## Phần cứng & Sơ đồ đấu nối

### Danh sách linh kiện chính

- **Vi điều khiển**: Kit ESP32 DevKit (ESP-WROOM-32)
- **Cảm biến**: MQ-2 (gas/khói), Cảm biến lửa hồng ngoại (YG1006, LM393), DHT22 (AM2302)
- **Hiển thị & Báo động**: Màn hình LCD 16x2 giao tiếp I2C (PCF8574), Module Buzzer chủ động, LED đỏ + điện trở 220 $\Omega$
- **Cơ cấu chấp hành**: Module Relay 2 kênh 5V, Bơm nước mini R385 + ống silicon & béc phun sương, Quạt tản nhiệt 8025, Động cơ Servo MG90S
- **Khối nguồn**: 2 pin Li-ion 18650 mắc nối tiếp (~7.4V) + Mạch hạ áp LM2596 (hạ xuống 5V cho khối điều khiển; tách riêng nguồn tải cho bơm & quạt qua tiếp điểm relay)
- **Mô hình**: Nhà mini chế tạo bằng tấm Formex

### Bảng phân bố chân (Pin Mapping)

| Thiết bị | Chân linh kiện | Chân ESP32 | Ghi chú |
| :--- | :--- | :--- | :--- |
| Cảm biến khí gas MQ-2 | `AO` | `GPIO34` | Kênh ADC1 (dùng được khi bật WiFi) |
| Cảm biến lửa | `DO` | `GPIO32` | Tín hiệu số (mức thấp khi có lửa) |
| Cảm biến DHT22 | `DATA` | `GPIO25` | Giao tiếp 1 dây |
| LED đỏ báo động | `Anode` (qua trở 220 $\Omega$) | `GPIO4` | Chỉ thị trạng thái |
| Còi báo động (Buzzer) | `IN` | `GPIO15` | Kích mức thấp |
| Relay bơm nước R385 | `IN1` | `GPIO19` | Kênh 1 |
| Relay quạt 8025 | `IN2` | `GPIO18` | Kênh 2 |
| Servo cửa MG90S | `Signal` | `GPIO5` | PWM 50 Hz (Đóng: 80°, Mở: 0°) |
| LCD 16x2 I2C | `SDA` / `SCL` | `GPIO21` / `GPIO22` | Tự động dò địa chỉ `0x27` / `0x3F` |

### Sơ đồ đấu nối

![Sơ đồ đấu nối mạch](Sơ%20đồ%20mạch.png)

---

## Cấu hình Blynk IoT

Xem hướng dẫn cấu hình chi tiết trong tài liệu [Cấu hình Blynk.pdf](Cấu%20hình%20Blynk.pdf).

### Datastreams (Virtual Pins)

| Virtual Pin | Tên Datastream | Kiểu dữ liệu | Phạm vi / Đơn vị | Chức năng |
| :--- | :--- | :--- | :--- | :--- |
| `V0` | `GAS` | Integer | `0 – 4095` | Giá trị ADC của MQ-2 đã lọc |
| `V1` | `Nhiet_do` | Double | `0 – 100` (°C) | Nhiệt độ từ DHT22 |
| `V2` | `Do_am` | Double | `0 – 100` (%) | Độ ẩm từ DHT22 |
| `V3` | `Lua` | Integer | `0` hoặc `1` | Trạng thái cháy (cập nhật tức thời) |
| `V4` | `Bom` | Integer | `0` hoặc `1` | Điều khiển tay bơm (chế độ Manual) |
| `V5` | `Quat` | Integer | `0` hoặc `1` | Điều khiển tay quạt (chế độ Manual) |
| `V6` | `Coi` | Integer | `0` hoặc `1` | Điều khiển tay còi (chế độ Manual) |
| `V7` | `Cua` | Integer | `0` hoặc `1` | Điều khiển tay cửa servo (chế độ Manual) |
| `V8` | `Che_do` | Integer | `0` / `1` | Chế độ vận hành (`0`: Auto, `1`: Manual) |
| `V9` | `Nguong_gas` | Integer | `0 – 4095` | Cài ngưỡng cảnh báo gas (`0`: tự động theo nền) |

### Events (Thông báo đẩy)

- `gas_alert` *(Warning)*: Gửi thông báo khi phát hiện khí gas cảnh báo / nguy hiểm (thời gian chống lặp 60 giây).
- `fire_alert` *(Critical)*: Gửi thông báo khẩn cấp khi phát hiện cháy (thời gian chống lặp 30 giây).

---

## Hướng dẫn cài đặt & Nạp code

1. **Cài đặt môi trường**:
   - Cài đặt **Arduino IDE** và gói hỗ trợ board **ESP32** (`esp32` by Espressif Systems).
   - Cài đặt các thư viện cần thiết qua Library Manager:
     - `Blynk`
     - `DHT sensor library` (Adafruit) & `Adafruit Unified Sensor`
     - `LiquidCrystal I2C`
     - `ESP32Servo`
2. **Cấu hình thông số kết nối**:
   - Mở file mã nguồn [Code/PCCC.ino](Code/PCCC.ino).
   - Cập nhật thông tin Blynk và WiFi ở đầu file:
     ```cpp
     #define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
     #define BLYNK_TEMPLATE_NAME "PCCC ESP32"
     #define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"

     const char* WIFI_SSID = "TEN_WIFI";
     const char* WIFI_PASS = "PASSWORD";
     ```
   - Kiểm tra các cờ đảo mức logic (`RELAY_ACTIVE_LOW`, `BUZZER_ACTIVE_LOW`, `FLAME_ACTIVE_LOW`, `LED_ACTIVE_LOW`) cho khớp với phần cứng thực tế.
3. **Biên dịch & Nạp chương trình**:
   - Chọn board `ESP32 Dev Module`, chọn đúng cổng COM và nhấn **Upload**.
   - Mở **Serial Monitor** ở tốc độ `115200 baud` để theo dõi log cảm biến và trạng thái hệ thống.

---

## Hình ảnh mô hình & Video demo

### Ảnh sản phẩm thực tế

| Tổng thể mô hình | Bố trí mạch & linh kiện bên trong | Mặt trước (LCD & cửa thoát hiểm) |
| :---: | :---: | :---: |
| ![Tổng thể mô hình](Ảnh%20sản%20phẩm/1795858912044_72007067179439911_728272954724661699_e26497be9785ce0589f61f3684bdce5c.jpg) | ![Bên trong mô hình](Ảnh%20sản%20phẩm/1795858912007_72007067179439911_728272954724661699_7dd273c485ce21a88654ce60371ecd96.jpg) | ![Mặt trước mô hình](Ảnh%20sản%20phẩm/1795858912055_72007067179439911_728272954724661699_efeccc1d0ad0c197f9ad07b07f050211.jpg) |

*(Xem thêm các ảnh khác trong thư mục [Ảnh sản phẩm/](Ảnh%20sản%20phẩm/))*

### Video demo chức năng

- [Test cảnh báo khí gas (cảnh báo và nguy hiểm).mp4](Demo%20chức%20năng/Test%20cảnh%20báo%20khí%20gas%20%28cảnh%20báo%20và%20nguy%20hiểm%29.mp4)
- [Test cảnh báo lửa.mp4](Demo%20chức%20năng/Test%20cảnh%20báo%20lửa.mp4)
- [Test cảnh báo nhiệt độ.mp4](Demo%20chức%20năng/Test%20cảnh%20báo%20nhiệt%20độ.mp4)

---

## Cấu trúc thư mục

```text
.
├── Code/
│   └── PCCC.ino                     # Mã nguồn firmware ESP32 (Arduino)
├── Demo chức năng/
│   ├── Test cảnh báo khí gas (cảnh báo và nguy hiểm).mp4
│   ├── Test cảnh báo lửa.mp4
│   └── Test cảnh báo nhiệt độ.mp4
├── Ảnh sản phẩm/                    # Hình ảnh hoàn thiện mô hình thực tế
├── Báo_Cáo_DACS_2.docx              # Báo cáo chi tiết Đồ án Cơ sở 2
├── Cấu hình Blynk.pdf               # Tài liệu hướng dẫn cấu hình Blynk
├── Sơ đồ mạch.png                   # Sơ đồ đấu nối phần cứng (Fritzing)
└── README.md                        # Tài liệu giới thiệu dự án
```

---

## Lưu ý an toàn

- Đây là **mô hình phục vụ học tập và nghiên cứu**, không nhằm thay thế hệ thống phòng cháy chữa cháy chuyên dụng đạt chuẩn ngoài thực tế.
- Khi kiểm thử, chỉ sử dụng lượng khí gas rất nhỏ và nguồn lửa nhỏ có kiểm soát trong không gian thông thoáng, có người giám sát; giữ khu vực chứa nước tách biệt khỏi mạch điện tử.
