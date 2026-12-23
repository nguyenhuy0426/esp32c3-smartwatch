# ESP32-C3 SmartWatch — Firmware `v2.6.0`

Firmware cho đồng hồ thông minh tự chế dựa trên **ESP32-C3**: đo nhịp tim (HR) ở cổ tay hoặc ngón tay, SpO2 ở ngón tay, phát hiện té ngã, hiển thị OLED và truyền dữ liệu qua BLE.

---

## Overview (English)

Firmware for a home-built smartwatch on a **DFRobot Beetle ESP32-C3** (RISC-V, Arduino core on ESP-IDF/FreeRTOS):
heart rate at the wrist or finger, SpO₂ at the finger, fall detection, a 128×64 OLED UI and BLE telemetry.

| | |
|---|---|
| **Sensors and bus** | MAX30102 PPG (0x57), MPU6050 IMU (0x68) and SSD1306 OLED (0x3C) on one 400 kHz I²C bus guarded by a mutex with an RAII guard and stuck-bus recovery. |
| **RTOS design** | FreeRTOS tasks: PPG (priority 3, 50 Hz), IMU (2, 40 Hz), UI (1, 5 Hz). Shared state sits behind one mutex; every task has a watchdog; repeated crashes boot into a safe mode. |
| **Signal processing** | `lib/ppg` is hardware-independent: Butterworth band-pass 0.7–4 Hz, fixed-point autocorrelation heart rate over a 12 s window with a signal-quality gate, ratio-of-ratios SpO₂, LED-current AGC and IMU motion rejection. |
| **Fall detection** | Free fall (< 0.4 g) followed by an impact (> 2.5 g) within 500 ms. |
| **Connectivity** | BLE (NimBLE) with LE Secure Connections passkey pairing shown on the OLED; Wi-Fi maintenance mode with OTA updates and automatic rollback; serial console over USB or BLE. Wi-Fi credentials live in NVS and the OTA password comes from an environment variable, never from the source. |
| **Tests** | `pio test -e native`: 120 Unity test cases in `test_core`, `test_motion` and `test_ppg`, all passing on 2026-12-23 (host tests, no watch needed). |
| **Bench result** | One subject at rest (2026-10-05): finger HR 62–66 bpm vs. a manual count of 62–66 bpm; SpO₂ 99.3–99.7 % vs. a medical oximeter at 98–100 %. Wrist readings are less available and less accurate; see the table below. The raw recordings are personal health data, so they are kept offline and are not in this repository. |
| **History** | Started as a two-person project: the first two commits (04/2026) are by teammate huynhvante. The v2 firmware (FreeRTOS tasks, `lib/ppg`, `lib/watch_core`, BLE security, OTA) was written by Nguyen Nhat Huy (10/2026). |

### Pins

| Signal | GPIO | Connects to |
|---|---|---|
| I²C SDA | 8 | MAX30102, MPU6050, SSD1306 |
| I²C SCL | 9 | MAX30102, MPU6050, SSD1306 |
| BTN1 (active low) | 10 | Next page; hold 3 s to open BLE pairing |
| BTN2 (active low) | 3 | Measuring site / start / confirm; hold 3 s for Wi-Fi maintenance mode |

### Quick start

Needs [PlatformIO](https://platformio.org/); the library versions are listed in `platformio.ini`.

```bash
git clone https://github.com/nguyenhuy0426/esp32c3-smartwatch.git
cd esp32c3-smartwatch
pio test -e native        # unit tests on the PC, no hardware
pio run -t upload         # build and flash over USB
pio device monitor        # serial console, type "help"
```

Set the Wi-Fi network and the OTA password from the watch's own console (`wifi`, `ota pass`); they are stored in the
chip's NVS, never in the source. When uploading over Wi-Fi, pass the password in the `OTA_PASSWORD` environment variable.

### Limits and privacy

- Hobby and learning project, **not a medical device**. The bench result above comes from one healthy subject at rest.
- SpO₂ is shown for the finger only; at the wrist the ratio was not repeatable enough.
- Fall detection has unit tests but no recorded trial with real falls in this repository.
- `tools/capture.py` writes recordings to `data/`, which Git ignores. Keep them private: they are health data.
- This repository has no license file yet.

The detailed documentation below is in Vietnamese.

---

## Mục lục

- [Tính năng](#tính-năng)
- [Phần cứng & sơ đồ chân](#phần-cứng--sơ-đồ-chân)
- [Cách đo cho đúng](#cách-đo-cho-đúng)
- [Kiến trúc phần mềm](#kiến-trúc-phần-mềm)
- [Thuật toán PPG](#thuật-toán-ppg)
- [Kết quả kiểm chứng](#kết-quả-kiểm-chứng)
- [Giao diện OLED & nút bấm](#giao-diện-oled--nút-bấm)
- [BLE Protocol](#ble-protocol)
- [Build, test, flash](#build-test-flash)
- [Serial console & công cụ phân tích](#serial-console--công-cụ-phân-tích)
- [Nạp code và debug không dây](#nạp-code-và-debug-không-dây)
- [Xử lý sự cố USB / I2C](#xử-lý-sự-cố-usb--i2c)

---

## Tính năng

| Tính năng | Mô tả |
|---|---|
| Nhịp tim (HR) | Tự tương quan (autocorrelation) trên cửa sổ 12 s, cập nhật mỗi giây, kèm chỉ số chất lượng tín hiệu (SQI) |
| SpO2 | Tỉ số R (ratio-of-ratios) chống nhiễu đồng pha, đường calib của Maxim. **Chỉ có ở chế độ ngón tay** |
| Vị trí đo | `wrist` (mặc định) / `finger`, lưu trong NVS, đổi bằng nút BTN2, lệnh serial hoặc BLE |
| AGC | Tự chỉnh dòng LED IR/Red theo mức DC (bắt nhanh, rồi khoá) |
| Chống chuyển động | Mức chuyển động từ MPU6050 dùng để chặn ước lượng xấu |
| Phát hiện té ngã | Rơi tự do (< 0.4 g) rồi va chạm (> 2.5 g) trong 500 ms |
| Đo chính xác | Phiên đo 20 s, lấy trung vị các ước lượng tin cậy |
| BLE, RTC, lịch sử | Gửi HR/SpO2/té ngã mỗi 1 s; đồng bộ giờ qua BLE; lịch sử 30 mẫu × 30 s |
| Không dây | Nạp firmware qua WiFi (OTA, tự rollback nếu bản mới hỏng); serial console qua BLE |
| Bảo mật BLE | Mọi dữ liệu và lệnh qua BLE cần ghép đôi bằng mã 6 số hiện trên OLED; kết nối được mã hoá (LE Secure Connections). Chỉ ghép đôi được khi chủ mở trên đồng hồ (giữ BTN1 3 s) |
| Tự hồi phục | Watchdog cho mọi task (kể cả BLE host), OLED tự cấu hình lại sau nhiễu nguồn, safe mode khi firmware crash liên tục |

---

## Phần cứng & sơ đồ chân

- **MCU:** DFRobot Beetle ESP32-C3 (RISC-V, không có FPU)
- **PPG:** MAX30102 (LED đỏ 660 nm + hồng ngoại 880 nm)
- **IMU:** MPU6050/MPU6500 (đặt ±8 g)
- **Màn hình:** OLED SSD1306 128×64, 2 nút bấm (active LOW, pull-up nội)

```
GPIO 8  (SDA) ─┬─ MAX30102 (0x57)      GPIO 10 → BTN1 (chuyển trang; giữ 3 s: ghép đôi BLE)
GPIO 9  (SCL) ─┼─ MPU6050  (0x68)      GPIO 3  → BTN2 (vị trí đo / đo / xác nhận; giữ 3 s: WiFi)
               └─ SSD1306  (0x3C)      I2C 400 kHz, timeout 20 ms
```

---

## Cách đo cho đúng

**Cổ tay (nhịp tim):**
1. Cảm biến ở mặt trên cổ tay (chỗ đeo đồng hồ), cách mỏm xương cổ tay 1–2 cm về phía khuỷu tay.
2. **Siết dây chặt** sao cho cảm biến áp sát da và không xê dịch, nhưng không gây đau hay tê. Đây là yếu tố quan trọng nhất: thời gian có số đo tăng từ 33% (dây vừa) lên 57% (dây chặt).
3. Giữ yên tay và các ngón tay. Cử động ngón tay làm gân cổ tay rung, gây nhiễu cùng dải tần với nhịp tim.
4. Khi tín hiệu chưa đủ tốt, máy hiện `--` chứ không hiện số sai.

**Ngón tay (nhịp tim + SpO2):** bấm BTN2 ở trang tổng quan để chuyển sang `finger`. Đặt nhẹ đầu ngón trỏ lên cảm biến, không đè mạnh, giữ yên khoảng 15 giây.

**Vì sao cổ tay không có SpO2:** khi máy đo y tế báo 98–100%, tỉ số R ở ngón tay lần nào cũng nằm trong 0.42–0.46. Ở cổ tay, R dao động từ 0.5 đến 1.85 tuỳ độ chặt dây (dây chặt ép các mạch máu nông mà ánh sáng đỏ đi tới, nên mạch ở kênh đỏ chìm xuống dưới mức nhiễu). Mức dao động này lớn ngang với mức thay đổi khi SpO2 tụt từ 98% xuống khoảng 88%. Vì vậy, nếu calib cố định thì người thiếu oxy vẫn có thể hiện số bình thường. Muốn có SpO2 ở cổ tay cần phần cứng khác (nhiều cặp LED/photodiode, khoảng cách lớn hơn) và hiệu chuẩn trên nhiều người. Xem `lib/ppg/src/site_profile.h`.

---

## Kiến trúc phần mềm

```
include/config.h      chân cắm, cấu hình cảm biến, AGC, thời gian, BLE UUID
lib/ppg/              xử lý tín hiệu, không phụ thuộc phần cứng, có unit test
  biquad              Butterworth thông dải 0.7–4 Hz (thiết kế lúc chạy)
  autocorr_hr         HR bằng tự tương quan, tính bằng số nguyên cố định (fixed point)
  beat_detector       phát hiện từng nhịp (để hiện tim nhấp nháy + trung vị RR)
  hr_tracker          cổng chất lượng, khoá/khoá lại, loại giá trị ngoại lai, giữ số
  spo2                ratio-of-ratios chống nhiễu đồng pha
  agc                 điều khiển dòng LED
  ppg_pipeline        ghép toàn bộ chuỗi xử lý
  site_profile        cấu hình theo vị trí đo (wrist / finger)
lib/watch_core/       đồng hồ mềm, té ngã, lịch sử BPM, phiên đo, sức khoẻ cảm biến,
                      thử firmware OTA, đếm crash liên tiếp (safe mode), có unit test
src/drivers/          bus I2C (mutex + RAII Guard, gỡ bus kẹt), MAX30102 (đọc FIFO burst), MPU6050, nút
src/tasks/            FreeRTOS: ppg (ưu tiên 3, 50 Hz), imu (2, 40 Hz), ui (1, 5 Hz)
src/settings/         cài đặt lưu NVS (vị trí đo)
src/comm/             BLE service + console BLE (Nordic UART), WiFi bảo trì / OTA (wifi_ota)
src/ui/ src/debug/   OLED (tự cấu hình lại); console (USB + BLE, xuất qua Log), chẩn đoán reset,
                      watchdog và safe mode (diag)
test/                 Unity trên env native (120 test)
data/                 bản ghi đo của bạn do capture.py tạo ra (Git bỏ qua, không đưa lên GitHub)
tools/                capture.py, analyze.py, replay/ (chạy lib/ppg trên PC), ota_upload.py (hook upload WiFi)
```

Trạng thái dùng chung nằm trong `AppState` (một mutex). Bus I2C có mutex riêng. Vị trí đo được đọc bằng atomic nên task PPG kiểm tra được ở mỗi chu kỳ.

---

## Thuật toán PPG

```
MAX30102: ADC 400 sps, trung bình 8 → 50 Hz, xung LED 411 µs (18-bit), dải 16384 nA
  │  đọc FIFO mỗi 20 ms (burst), tốc độ thực đo theo đồng hồ CPU (~49.5 Hz)
  ▼
phát hiện tiếp xúc → bám DC (EMA 1 s) → thông dải 0.7–4 Hz → đảo dấu (tâm thu = đỉnh)
  ├─ kênh IR−Red: triệt ánh sáng lọt vào (cộng cùng số đếm vào cả hai kênh)
  ├─ bộ phát hiện nhịp (lookahead + chu kỳ trơ)
  └─ cửa sổ 12 s, mỗi 1 s:
       tự tương quan chuẩn hoá trên IR−Red và IR → HR + SQI
       (chống bắt nhầm hoạ âm, nội suy parabol, phạt ứng viên < 60 BPM sát cạnh lọc)
       tracker: cần 3 ứng viên SQI ≥ 0.40 khớp nhau mới khoá; khi đã khoá thì làm mượt EMA
       SpO2 (chỉ ở finger): R = (DCir/DCred)·Cov(red,u)/Cov(ir,u), u = ir − red
                            SpO2 = −45.060R² + 30.354R + 94.845, chỉ hợp lệ khi R ∈ [0.2, 1.1]
```

Một chu kỳ ước lượng tốn khoảng 24 ms CPU (tự tương quan bằng số nguyên vì chip không có FPU). RAM 42 KB (12.9%), Flash 607 KB (46.3%).

---

## Kết quả kiểm chứng

Tất cả đo trên một người, ở trạng thái nghỉ, ngày 2026-10-05.

| Phiên | Vị trí | Có số HR | HR thiết bị | Đối chiếu | SpO2 thiết bị | Máy y tế |
|---|---|---|---|---|---|---|
| finger2 | ngón tay | 86% | 62–64 | đếm tay 31–33 nhịp/30 s (62–66) | 99.3 | 98–100 |
| finger3 | ngón tay | 89% | 65–66 | máy y tế 60–65 | 99.7 | 98–100 |
| wrist_fit1 | cổ tay, dây vừa | 33% | 58–59 (đoạn yên) | máy y tế 60–65 | — | — |
| wrist_fit2 | cổ tay, dây chặt | 57% | 62–68 (TB 64.7) | máy y tế 69–72 | — | 98–100 |

Firmware cũ (v1.1.0) cho ra 47/191/192 BPM trên cùng loại dữ liệu cổ tay.

---

## Giao diện OLED & nút bấm

| Trang | Nội dung | BTN2 |
|---|---|---|
| 0 Tổng quan | giờ, HR (tim nhấp nháy theo nhịp), vị trí đo, SpO2 (cổ tay: `finger only`), Q (SQI), té ngã, BLE | đổi `wrist` ↔ `finger` |
| 1 Nhịp tim | biểu đồ lịch sử, min/max, phiên đo 20 s | bắt đầu đo |
| 2 Té ngã | gia tốc, nguy cơ, uptime | xoá cảnh báo |

BTN1 chuyển trang. Nút dùng ISR, chống dội 250 ms. Bấm ngắn có tác dụng khi **nhả** nút; giữ 3 s là lệnh khác:

| Giữ 3 s | Tác dụng |
|---|---|
| BTN1 | Mở ghép đôi BLE trong 2 phút (màn hình `BLE PAIRING OPEN`); bấm BTN1 lần nữa để huỷ. Khi màn hình ghép đôi đang hiện, BTN2 bấm ngắn không có tác dụng; cảnh báo té ngã vẫn hiện đè lên nó |
| BTN2 | Bật WiFi bảo trì (như `ota on`): nạp firmware được mà không cần cáp USB hay thiết bị đã ghép đôi. Cần đã lưu tên WiFi, mật khẩu WiFi và mật khẩu OTA (mục Không dây) |

---

## BLE Protocol

**Tên:** `ESP32-SmartWatch_TE`, **Service:** `4fafc201-1fb5-459e-8fcc-c5c9c331914b`

| Characteristic | UUID (đuôi) | Thuộc tính | Định dạng |
|---|---|---|---|
| MPU | `...26a8` | READ, NOTIFY | `M:v1\|...\|v8` (độ lớn gia tốc, mỗi lần 8 mẫu) |
| Health | `...26aa` | READ, NOTIFY | `B:<bpm>,S:<spo2>,F:<contact>,FALL:<0/1>,PI:<perfusion index>,MOV:<chuyển động 0-2>` mỗi 1 s, 0 = chưa có số |
| Command | `...26a9` | WRITE | `FALL:YES`, `FALL:NO`, `RESET`, `SITE:WRIST`, `SITE:FINGER` |
| Datetime | `...26ab` | WRITE | `YYYY-MM-DD HH:MM:SS` |

**Console:** service Nordic UART `6e400001-b5a3-f393-e0a9-e50e24dcca9e`: RX `6e400002-…` (WRITE, lệnh gửi vào), TX `6e400003-…` (NOTIFY, mọi output của console). Cho phép 2 thiết bị kết nối cùng lúc (app điện thoại + laptop), MTU 247.

**Bảo mật (từ v2.6.0):** mọi characteristic ở trên, kể cả việc bật NOTIFY, chỉ dùng được qua kết nối đã **ghép đôi bằng mã** và mã hoá.
- **Ghép đôi thiết bị mới:**
  1. Giữ BTN1 3 s. OLED hiện `BLE PAIRING OPEN` và đếm ngược 2 phút. Lệnh `ble pair` (qua USB hoặc thiết bị đã ghép đôi) cũng mở được.
  2. Kết nối từ điện thoại hoặc laptop. Đồng hồ hiện mã 6 số ngẫu nhiên (`BLE PAIRING CODE`).
  3. Nhập mã trên điện thoại hoặc laptop trong khoảng 30 s.
  - Mỗi lần ghép đôi có một mã mới.
  - Mỗi lần mở chỉ ghép được một thiết bị, và ghép xong thì tự đóng.
  - Nhập sai mã thì kết nối bị ngắt. Vẫn trong 2 phút đó, kết nối lại để thử lần nữa.
- **Khi chưa mở ghép đôi:** thiết bị lạ không làm hiện được mã. Thiết bị lạ cũng không xoá hay thay được ghép đôi đã có: yêu cầu "ghép lại" từ một địa chỉ đã ghép bị từ chối.
- **Các lần sau:** thiết bị đã ghép đôi tự mã hoá khi kết nối lại, không phải nhập mã nữa.
  - Khoá lưu trong NVS, tối đa 3 thiết bị.
  - Ghép thiết bị thứ 4 sẽ đẩy ra thiết bị ghép lâu nhất.
- Chỉ chấp nhận LE Secure Connections có mã (passkey).
  - Kiểu ghép cũ (legacy) bị từ chối, vì mã của nó bẻ được nếu có người nghe lén lúc ghép.
  - Kiểu "Just Works" (không có mã) cũng không được chấp nhận: khoá bị xoá ngay và kết nối bị ngắt. Khoá này cũng không được đẩy ghép đôi của chủ ra khỏi bộ nhớ.
  - Ghép đôi không có mã của firmware cũ bị xoá khi khởi động.
- Kết nối nào chưa được bảo vệ sau 60 s thì bị ngắt.
- Android và iOS tự hiện hộp thoại nhập mã khi app đọc/ghi lần đầu. App không cần đổi, miễn là nó chịu thử lại sau khi ghép đôi xong. Nhớ giữ BTN1 trước khi kết nối.
- **Lệnh:**
  - `ble`: số thiết bị đã ghép, trạng thái ghép đôi và các kết nối hiện tại.
  - `ble forget`: xoá mọi ghép đôi và ngắt mọi kết nối. Sau đó phải xoá đồng hồ khỏi danh sách Bluetooth của điện thoại/laptop rồi mới ghép lại được.
- **Thiết bị đã ghép đôi có toàn quyền**, như cáp USB: đổi WiFi, mật khẩu OTA, nạp firmware. Mất điện thoại đã ghép thì gõ `ble forget` từ laptop, hoặc từ USB.
- **Giới hạn còn lại:** khi đang mở ghép đôi, kẻ giả địa chỉ của một thiết bị đã ghép có thể xoá ghép đôi đó. Kẻ đó vẫn không vào được nếu không có mã. Ngoài cửa sổ 2 phút thì không làm được.

---

## Build, test, flash

```bash
pio test -e native                          # 120 unit test (lib/ppg + lib/watch_core)
pio run -e dfrobot_beetle_esp32c3 -t upload  # build + nạp
pio device monitor -b 115200
```

Nạp qua WiFi và xem console qua BLE: xem [Nạp code và debug không dây](#nạp-code-và-debug-không-dây).

---

## Serial console & công cụ phân tích

Lệnh qua USB serial hoặc console BLE: `help`, `stats` (1 dòng `H,...` mỗi giây), `raw` (mọi mẫu `R,...`), `quiet`, `scan`, `site [wrist|finger]`, `diag`, `i2ctest`, `ppgglitch`, `oledglitch`, `hangtest`, `reboot` (xem mục Xử lý sự cố), `ota`, `wifi` (xem mục Không dây), `ble`, `ble pair`, `ble forget` (xem BLE Protocol).

```bash
python3 tools/capture.py --seconds 120 --site wrist --out data/wrist1   # ghi raw + ước lượng
python3 tools/capture.py --port /tmp/ttyBLE --seconds 120 --out data/w2  # cùng thứ đó qua BLE
python3 tools/analyze.py data/wrist1 --ref-bpm 65                       # phổ độc lập, vẽ đồ thị
tools/replay/build.sh && .pio/replay data/wrist1 --site wrist --ref 65 --quiet window=12
```

`replay` chạy đúng mã `lib/ppg` của firmware trên file đã ghi và cho kết quả trùng khớp với thiết bị. Nhờ vậy có thể thử thay đổi thuật toán mà không phải đo lại. Nhớ build lại replay mỗi khi sửa `lib/ppg`.

---

## Nạp code và debug không dây

- **Nạp code:** qua WiFi bằng ArduinoOTA (`espota`), có mật khẩu.
- **Console:** qua BLE, dùng service Nordic UART; trên laptop `ble-serial` tạo cổng ảo `/tmp/ttyBLE`.

Bình thường WiFi tắt, vì nó tốn điện và xung phát sóng làm nhiễu PPG. Nó chỉ bật khi gõ lệnh `ota on` hoặc giữ BTN2 3 s (gọi là chế độ bảo trì), và tự tắt sau 10 phút không có lần nạp nào.

### Cài đặt một lần

**1. Nạp firmware này qua USB.** Firmware này đổi bảng phân vùng (`min_spiffs.csv`: 2 khe chương trình × 1,875 MB), mà bảng phân vùng chỉ đổi được qua USB.

**2. Lưu WiFi và mật khẩu OTA vào đồng hồ.** Gõ trong `pio device monitor` qua USB:

```
wifi ssid <tên WiFi 2.4 GHz>
wifi pass <mật khẩu WiFi>
ota pass <mật khẩu OTA, ít nhất 8 ký tự>
```

- Ba giá trị này nằm trong NVS. Firmware không bao giờ in hai mật khẩu ra; tên WiFi thì có in (lệnh `ota`/`wifi`).
- Từ v2.6.0 cũng gõ được qua console BLE, vì kết nối BLE đã được ghép đôi và mã hoá.
- `wifi forget` xoá cả ba. `ota` hoặc `wifi` cho xem trạng thái.

**3. Chuẩn bị laptop.**

```bash
export OTA_PASSWORD='<mật khẩu OTA>'     # đặt trong ~/.bashrc; đừng ghi vào project
sudo ufw allow from 192.168.1.0/24 to any port 3233 proto tcp   # đồng hồ kết nối ngược về laptop ở cổng này
pipx install ble-serial                  # hoặc: python3 -m venv ~/.venvs/ble && ~/.venvs/ble/bin/pip install ble-serial
```

Đổi `192.168.1.0/24` thành dải mạng LAN của bạn. `tools/ota_upload.py` cố định cổng 3233 cho `espota` và lấy mật khẩu từ biến `OTA_PASSWORD`.

### Xem console qua BLE

**Ghép đôi laptop một lần** (Linux/BlueZ).

Laptop cần:
- adapter có LE Secure Connections: `btmgmt info` có `secure-conn` trong *current settings*; bật bằng `sudo btmgmt sc on`;
- một agent nhập được mã (`KeyboardOnly` hoặc `KeyboardDisplay`). Agent `DisplayYesNo`, hoặc không có agent, sẽ ra "Just Works" và bị từ chối.

```bash
bluetoothctl
# trong bluetoothctl:
agent KeyboardOnly
default-agent
pairable on
scan le                     # chờ thấy ESP32-SmartWatch_TE, rồi: scan off
# trên đồng hồ: giữ BTN1 3 s (BLE PAIRING OPEN)
pair <MAC>                  # nhập mã 6 số đang hiện trên đồng hồ
trust <MAC>
exit
```

Sau đó `ble-serial` kết nối như thường; BlueZ tự mã hoá bằng khoá đã lưu. Nếu desktop (GNOME) tự hiện hộp thoại hỏi mã khi `ble-serial` kết nối, nhập mã trên đồng hồ vào đó cũng được.

```bash
ble-scan                                  # tìm địa chỉ MAC của ESP32-SmartWatch_TE
ble-serial -d <MAC> -w 6e400002-b5a3-f393-e0a9-e50e24dcca9e -r 6e400003-b5a3-f393-e0a9-e50e24dcca9e
pio device monitor -p /tmp/ttyBLE --echo  # ở terminal khác; hoặc capture.py --port /tmp/ttyBLE
```

- Mở cổng BLE **không reset chip**, khác với USB.
- Nếu `ble-serial` báo `Device ... disconnected` rồi `Shutdown` ngay sau khi kết nối (BlueZ đôi khi hỏng lần kết nối đầu), chạy lại lệnh.
- Mọi output của console (`Log`) đi ra cả USB lẫn BLE. Các lệnh dùng như trên USB.
- Output bị dồn khi link BLE quá chậm sẽ bị bỏ, và console báo `BLE too slow: N bytes ... dropped`.
- Log lúc khởi động không xem được qua BLE. Gõ `diag` để xem lý do reset và phiên trước.
- Không kết nối được sau khi ghép đôi (`ble-serial` báo lỗi ngay, hoặc điện thoại báo sai khoá): một bên còn khoá cũ, ví dụ sau `ble forget` hoặc sau khi xoá NVS. Xoá thiết bị ở cả hai bên (`ble forget` trên đồng hồ; `remove <MAC>` trong `bluetoothctl` hoặc "Quên thiết bị" trên điện thoại) rồi ghép đôi lại.

### Nạp qua WiFi

```
ota on                                               # trong console (BLE hoặc USB)
pio run -t upload --upload-port smartwatch.local     # trên laptop, khi đã thấy "[OTA] ready"
```

Đồng hồ in tiến độ (`[OTA] 10%`…), kiểm tra MD5, rồi khởi động lại vào firmware mới. Nếu `smartwatch.local` không phân giải được, dùng IP in ở dòng `[OTA] ready`.

### Tự rollback

Lần khởi động đầu sau khi nạp OTA, firmware mới ở trạng thái **thử**:
- Nó tự bật WiFi và chỉ được giữ lại khi đã chạy khoẻ 15 s liền: cả 3 task còn heartbeat **và** WiFi/OTA kết nối lại được. Nhờ vậy lần nạp sau vẫn qua WiFi được.
- Nếu không đạt trong 90 s, hoặc chip crash/reset trước đó, bootloader tự quay về firmware trước.

Log mẫu:

```
[OTA] first boot of v2.4.0 (app1): on trial - kept after 15 s healthy on WiFi, else rolled back within 90 s ...
[OTA] new firmware v2.4.0 confirmed: it stays
```

**Lưu ý:**
- Trong 90 s thử đó, **đừng mở cổng USB**: mở cổng là reset chip, và firmware mới sẽ bị coi là hỏng.
- Nếu firmware mới bị treo, kể cả treo ngay trong `setup()`, một timer chạy từ đầu `setup()` vẫn ép rollback ở giây thứ 95.
- Bảng phân vùng không đổi được qua OTA.
- GDB/JTAG chỉ chạy qua USB (ESP32-C3 không có JTAG không dây).
- Mật khẩu OTA được kiểm bằng MD5 challenge của ArduinoOTA, chỉ đủ an toàn trong mạng nhà.
- Console BLE chỉ dùng được sau khi ghép đôi bằng mã hiện trên đồng hồ, nên nó được tin như USB: mọi lệnh, kể cả mật khẩu, `hangtest` và `reboot`, đều nhận qua BLE.
- Không có cáp và không có thiết bị nào ghép đôi được (ví dụ laptop không hỗ trợ Secure Connections): giữ BTN2 3 s để bật WiFi, rồi nạp lại firmware như thường.
- ESP32-C3 chỉ chạy WiFi 2.4 GHz.

| Triệu chứng | Nguyên nhân thường gặp |
|---|---|
| `network not found` | Mạng 5 GHz, sai tên, hoặc ở quá xa |
| `connection refused - wrong password?` | Sai mật khẩu WiFi (sửa bằng `wifi pass ...`) |
| `espota` dừng ở *Waiting for device* | Firewall chặn cổng 3233 |
| `upload failed: wrong OTA password` | `OTA_PASSWORD` khác với mật khẩu đã lưu bằng `ota pass` |

---

## Xử lý sự cố USB / I2C

**Mở cổng serial là reset chip.** Mỗi lần monitor, `capture.py` hay trình nạp mở `/dev/ttyACM0`, ESP32-C3 khởi động lại (lý do `USB host`), còn cảm biến vẫn có điện. Nếu lúc đó một cảm biến đang gửi dữ liệu, nó giữ SDA ở mức thấp và chặn cả bus (đo được 5/40 lần). Lúc khởi động, firmware tự phát xung SCL để gỡ bus, rồi mới khởi tạo cảm biến.

**Cảm biến tự phục hồi.** Task PPG và IMU coi một cảm biến là mất kết nối khi:
- đọc lỗi liên tiếp (MAX30102: 5 lần; MPU6050: 10 lần), hoặc
- MAX30102 không gửi mẫu nào trong 1 s. Trường hợp này xảy ra khi sụt nguồn làm nó trở về trạng thái mới bật: vẫn trả lời trên bus nhưng ngừng lấy mẫu.

Khi đó firmware khởi tạo lại cảm biến mỗi giây. Nó gỡ bus trước nếu lỗi nằm ở bus, hoặc nếu lần thử trước đã thất bại (cảm biến im lặng mà khởi tạo lại cũng lỗi thì có thể bus đã kẹt). Sau khi cấu hình, firmware đọc lại các thanh ghi của MAX30102: một lệnh ghi bị nhiễu làm mất sẽ bị phát hiện (`settings did not take`) và được thử lại, thay vì để cảm biến đứng yên ở trạng thái mới bật. OLED hiện `PPG sensor error` cho tới khi cảm biến hoạt động lại. Cảm biến lỗi ngay lúc khởi động cũng được thử lại như vậy.

**Watchdog: treo kiểu nào cũng tự khởi động lại.** Lần khởi động sau ghi rõ lý do và chỗ bị treo.

| Kiểu treo | Cơ chế cứu | Thời gian |
|---|---|---|
| Task `ppg`, `imu` hoặc `ui` bị kẹt | Task watchdog | 5 s |
| Một task chạy vòng lặp chiếm hết CPU | Task watchdog (các task khác không được chạy) | 5 s |
| Treo trong `setup()` lúc khởi động | Task watchdog canh `setup()` | 5 s |
| Treo với ngắt bị tắt | Interrupt watchdog | 0,3 s |
| Task `ota` (WiFi) bị kẹt | Watchdog mềm do task `ui` kiểm tra; mềm hơn vì một lần nạp chặn task vài giây | 30 s |
| BLE host (task `nimble_host` của thư viện) bị kẹt | Watchdog mềm: mỗi giây gửi một sự kiện "probe" vào hàng đợi của host; host xử lý thì heartbeat `ble` được cập nhật. Tắt trong safe mode, để không cắt ngang việc nạp qua WiFi | 30 s |
| BLE ngừng quảng bá (app điện thoại không kết nối lại được) | Task `ui` thấy quảng bá tắt 2 lần kiểm tra liền khi còn chỗ cho client, bật lại (`[BLE] advertising had stopped`) | 2 s |
| OLED tối hoặc méo hình sau nhiễu nguồn/bus | Mỗi giây gửi lại toàn bộ cấu hình SSD1306; nếu OLED từng mất kết nối hoặc báo đang tắt thì gửi lại cả khung hình | ≤ 1 s |
| Crash, tràn stack, sụt áp | ESP-IDF tự reset | ngay |
| Firmware mới nạp qua WiFi hỏng | Tự quay về bản cũ (mục Nạp code và debug không dây) | ≤ 95 s |
| Firmware đã được giữ lại nhưng crash liên tục | Safe mode (bên dưới) | sau 3 lần crash |

Lệnh `hangtest <ppg|imu|ui|ota|ble|spin|irq|setup>` (qua USB, hoặc console BLE đã ghép đôi từ v2.6.0) cố ý gây từng kiểu treo để kiểm tra. Ngày 2026-10-06 cả 8 kiểu đều tự hồi phục (`ble` sau 30 s), cảm biến chạy lại với 0 lỗi I2C. Mất khoảng 5,5 s cho các kiểu dùng task watchdog, 0,4 s với `irq`, 30 s với `ota`.

**Safe mode khi firmware crash liên tục.** Rollback chỉ bảo vệ lần khởi động đầu của firmware mới. Firmware đã được giữ lại mà vẫn crash ở mỗi lần khởi động (lỗi chỉ lộ ra với một cảm biến, một cài đặt...) sẽ reboot mãi. Vì vậy:
- Đồng hồ đếm số lần crash liên tiếp trong RTC RAM. Tính là crash: panic, task/interrupt watchdog, watchdog mềm. Không tính: sụt áp (lỗi nguồn), mở cổng USB, `reboot`, nạp firmware.
- Chạy được 60 s là chuỗi crash kết thúc (`[DIAG] up 60 s: crash streak over`). Rút điện hoặc nạp bản build khác cũng xoá chuỗi.
- Đến lần crash thứ 3 liên tiếp, lần khởi động sau vào **safe mode**: không cảm biến, không task đo. Chỉ chạy OLED (`SAFE MODE: crash loop`), console USB + BLE (đọc `diag` để biết vì sao crash) và WiFi bảo trì luôn bật, để nạp bản sửa qua WiFi như bình thường.
- Thoát safe mode: nạp firmware mới; hoặc gõ `reboot`; hoặc chờ 10 phút, đồng hồ tự thử lại chế độ thường. Nếu lại crash ngay một lần nữa, nó quay về safe mode. Như vậy lỗi thoáng qua không làm đồng hồ ngừng đo mãi, còn lỗi cố định chỉ gây một lần crash mỗi 10 phút.
- Cách thử: gõ `hangtest ui` 3 lần, mỗi lần trong vòng 60 s sau khi khởi động. Ngược lại, khi thử watchdog bằng `hangtest`, mỗi lần đều tính là một crash: chờ hơn 60 s sau khi khởi động rồi mới gõ lệnh kế tiếp, nếu không muốn vào safe mode.
- Giới hạn: firmware crash chậm hơn 60 s một lần sẽ không vào safe mode. Watchdog vẫn khởi động lại nó mỗi lần, nên đồng hồ vẫn đo được phần lớn thời gian.

**Đọc log khởi động:**

```
[DIAG] boot #3 since power-on, reset: BROWNOUT (3.3 V sagged: ...)
[DIAG] previous session: up 34.2 s, stopped at stage 'ble', I2C bus at boot: stuck, released
[DIAG]   MAX30102 I2C errors 12 (last: no ACK ...), lost 1x, recovered 1x
[I2C] idle lines: SDA pulled up, SCL pulled up
```

Bản ghi "previous session" nằm trong RTC RAM nên giữ được qua mọi kiểu reset, trừ khi mất nguồn hẳn.

| `reset:` | Ý nghĩa |
|---|---|
| `POWER-ON` | Vừa cắm cáp, hoặc mất điện hoàn toàn |
| `BROWNOUT` | Nguồn 3,3 V bị sụt: cáp/cổng yếu, dây nguồn lỏng, dòng tăng đột ngột |
| `USB host` | Máy tính mở cổng serial, hoặc trình nạp reset chip |
| `TASK WATCHDOG` | Một task bị treo (xem dòng `last heartbeat`) |
| `INTERRUPT WATCHDOG` | Code chạy quá lâu khi ngắt đang tắt |
| `software restart` | Khởi động lại có chủ đích: sau khi nạp OTA, rollback, `reboot`, thử lại từ safe mode, hoặc watchdog mềm (dòng `restarted by the soft watchdog`) |
| `CRASH` | Firmware bị panic (backtrace đã in ra trước khi reset) |

**Lệnh chẩn đoán:**
- `diag`: lý do reset, số lỗi I2C của từng thiết bị (2 cảm biến và OLED), số lần mất/phục hồi, tuổi heartbeat của từng task, số crash liên tiếp, bản ghi phiên trước.
- `i2ctest`: đọc thanh ghi ID 200 lần mỗi thiết bị ở 100 kHz và 400 kHz.
  - Chỉ lỗi ở 400 kHz: sườn xung chậm (điện trở kéo lên yếu, dây dài).
  - Lỗi ở cả hai tốc độ: tiếp xúc lỏng hoặc nguồn có vấn đề.
- `ppgglitch`: đưa MAX30102 về trạng thái mới bật nguồn, để kiểm tra rằng nó tự phục hồi trong khoảng 1 s.
- `oledglitch`: tắt OLED và đổi chế độ ghi bộ nhớ của nó như một lần nhiễu nguồn, để kiểm tra rằng màn hình tự sáng lại trong 1 s.
- `hangtest <kiểu>`: cố ý làm treo để kiểm tra watchdog (bảng trên). Đồng hồ sẽ khởi động lại; `hangtest setup` làm lần khởi động kế tiếp treo trong `setup()`, chỉ một lần.
- `reboot`: khởi động lại, thoát safe mode.

**Máy tính không nhận cổng nhưng OLED vẫn chạy:** đây là lỗi phần cứng ở cặp dây dữ liệu USB D+/D−, không phải lỗi firmware. Dây 5 V/GND vẫn tốt nên board vẫn chạy. Dấu hiệu trong `journalctl -k`: `error -71`, `new low-speed USB device`, `Cannot enable. Maybe the USB cable is bad?`. Cách xử lý:
- Dùng cáp dữ liệu ngắn và tốt.
- Thử lật đầu USB-C, hoặc đổi cổng trên laptop.
- Cố định cáp và board để dây cảm biến không kéo vào đầu USB-C.
- Nếu vẫn chập chờn: kiểm tra mối hàn của cổng USB-C trên Beetle.
