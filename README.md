# Cánh Tay Robot Điều Khiển Bằng Tín Hiệu sEMG (ESP32-S3 + TinyML)

> Đề tài Nghiên cứu Khoa học Sinh viên — Mã số: **`27-SV-2026-VT2`**  
> Học viện Công nghệ Bưu chính Viễn thông (PTIT — Cơ sở TP.HCM, Khoa Viễn Thông 2)

[![MCU](https://img.shields.io/badge/MCU-ESP32--S3%20N16R8-blue.svg)](https://www.espressif.com/en/products/socs/esp32-s3)
[![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20FreeRTOS-00979D.svg)](https://www.freertos.org/)
[![Edge AI](https://img.shields.io/badge/Edge%20AI-Edge%20Impulse%20(TinyML)-6B4FBB.svg)](https://edgeimpulse.com/)
[![Logger](https://img.shields.io/badge/Logger-Python%20%2F%20PySide6-3776AB.svg)](https://doc.qt.io/qtforpython-6/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Hệ thống bàn tay giả 5 ngón in 3D chi phí thấp hướng tới hỗ trợ người khuyết tật chi trên dưới khuỷu tay, thực hiện trọn vẹn chuỗi xử lý tại biên (Edge): thu nhận tín hiệu điện cơ bề mặt (**sEMG**) 4 kênh từ cẳng tay → lọc nhiễu lưới điện 50/100 Hz → phân loại 5 cử chỉ bằng mô hình **TinyML** chạy trực tiếp trên **ESP32-S3** hai nhân → điều khiển **5 servo MG90S** qua mạch **PCA9685** kết hợp phản hồi lực nắm chống kẹt bằng **4 cảm biến FSR400**.

---

## Tính năng nổi bật

- **Xử lý thời gian thực hai nhân trên ESP32-S3 (FreeRTOS):**
  - **Core 0:** Lấy mẫu ADC 12-bit 4 kênh ở tần số `1 kHz` + lọc trung bình trượt `20 ms` (triệt nhiễu lưới điện `50 Hz` và các hài `100/150/200/250 Hz`), giảm tần số xuống `100 Hz` ghi vào bộ đệm vòng.
  - **Core 1:** Chạy suy luận mô hình Edge Impulse trên cửa sổ trượt `1000 ms` (bước trượt `100 ms`), lọc ngưỡng tin cậy `≥ 0.80`, bỏ phiếu đa số `3/5` và xuất lệnh điều khiển servo qua I2C.
- **Đồng nhất tiền xử lý giữa huấn luyện và vận hành:** Firmware thu dữ liệu và firmware suy luận dùng chung một cấu hình lấy mẫu và bộ lọc `boxcar 20 ms → 100 Hz` nhằm tránh sai lệch phân phối dữ liệu.
- **Phần mềm thu thập & kiểm định dữ liệu (`EMG Logger` — Python/PySide6):**
  - Quy trình thu chuẩn hóa `8 giây/trial` (`Rest 2s → Cue 1s → Hold 3s → Relax 2s`), gắn mốc sự kiện theo `TIME_US` (`micros()`) từ ESP32-S3 để loại bỏ trễ đồng hồ máy tính.
  - Tự động kiểm tra chất lượng (**QC**): phát hiện mất gói (`SEQ`), reset board, sai tần số, trễ nhịp (`max_dt`), bão hòa ADC và kênh mất tín hiệu; hỗ trợ chế độ **TEST PHẦN CỨNG** trước khi ghi dataset.
- **Phản hồi lực nắm & bảo vệ chống kẹt:** 4 cảm biến lực **FSR400** gắn tại đầu ngón cái, ngón trỏ, ngón giữa và lòng bàn tay, lấy mẫu chu kỳ `10 ms` trên Core 1 và tự động dừng servo đang gập khi lực chạm ngưỡng `≥ 80%` thang đo ADC (`3276/4095`) duy trì liên tiếp `20 ms`.

---

## Kiến trúc hệ thống

```mermaid
flowchart LR
    subgraph SENSING["Khối cảm biến (Cẳng tay)"]
        EMG["4x Muscle Sensor v3 (sEMG Envelope)"]
    end

    subgraph MCU["ESP32-S3 N16R8 (FreeRTOS Dual-Core)"]
        C0["Core 0: ADC 12-bit 1 kHz + Boxcar 20 ms -> 100 Hz"]
        RB["Ring Buffer (100 samples = 1000 ms)"]
        C1_AI["Core 1: Edge Impulse (Spectral FFT + MLP 64-32-5)"]
        C1_VOTE["Ngưỡng >= 0.80 + Bỏ phiếu 3/5"]
        C1_FSR["Core 1: Giám sát lực FSR400 (chu kỳ 10 ms)"]
    end

    subgraph ACTUATION["Cơ cấu chấp hành (Bàn tay in 3D)"]
        PCA["PCA9685 (I2C SDA=8, SCL=9, PWM 50 Hz)"]
        SERVO["5x Servo MG90S (5 ngón độc lập)"]
        FSR["4x FSR400 (Ngón cái, Trỏ, Giữa, Lòng bàn tay)"]
    end

    subgraph OFFLINE["Quy trình thu dữ liệu & Huấn luyện (Offline)"]
        LOG["EMG Logger (Python/PySide6, 921600 baud)"]
        DATA["Dataset CSV + metadata.json"]
        EI["Edge Impulse Studio -> Arduino SDK"]
    end

    EMG --> C0
    C0 --> RB --> C1_AI --> C1_VOTE --> PCA --> SERVO
    FSR --> C1_FSR --> PCA
    C0 -. "USB Serial (SEQ, TIME_US, CH1..CH4)" .-> LOG --> DATA --> EI -. "Export C++ Library" .-> C1_AI
```

---

## Phần cứng & Sơ đồ kết nối

### Danh sách linh kiện (BOM)

| STT | Linh kiện | Thông số chính | SL | Chức năng |
| :-: | :--- | :--- | :-: | :--- |
| 1 | **ESP32-S3 DevKitC N16R8** | Dual-core Xtensa LX7 240 MHz, ADC 12-bit, 16 MB Flash, 8 MB PSRAM | 1 | Lấy mẫu EMG/FSR, chạy TinyML, điều khiển PCA9685 |
| 2 | **Cảm biến EMG Muscle Sensor v3** | Khuếch đại vi sai, chỉnh lưu, làm mượt (ngõ ra đường bao), nguồn `±5 V` | 4 | Thu tín hiệu sEMG từ 4 vị trí cơ cẳng tay |
| 3 | **Điện cực dán bề mặt & cáp 3.5 mm** | 3 điện cực/cảm biến (2 đo + 1 tham chiếu) | 4 bộ | Tiếp xúc da — cảm biến |
| 4 | **Mạch PWM PCA9685** | 16 kênh, 12-bit, giao tiếp I2C, `50 Hz` | 1 | Phát xung PWM điều khiển 5 servo |
| 5 | **Servo MG90S** | Bánh răng kim loại, `4.8–6 V`, mô-men `1.8–2.2 kg·cm` | 5 | Dẫn động độc lập 5 ngón tay |
| 6 | **Cảm biến lực FSR400** | Dải đo `~0.2–10 N` (`~20 g – 1 kg`) | 4 | Đo áp lực nén đầu ngón tay & lòng bàn tay |
| 7 | **Khung bàn tay 5 ngón in 3D & băng đeo** | In 3D, dẫn động từng ngón + băng cố định cẳng tay | 1 | Kết cấu cơ khí và gá đặt điện cực |
| 8 | **Khối nguồn 3S & mạch hạ áp/nguồn đôi** | 3x pin 18650 3S (`~11.1 V`) + BMS 3S; 2x Buck LM2596 (`5 V`, `6 V`); 1x DC-DC đơn sang đôi (`±5 V`) | 1 bộ | Cấp nguồn tách nhánh cho ESP32-S3 (`5 V`), Servo (`6 V`) và EMG (`±5 V`), dùng chung GND |

### Ánh xạ chân kết nối (Pinout)

| Chức năng | Chân ESP32-S3 / Kênh PCA9685 | Ghi chú kỹ thuật |
| :--- | :--- | :--- |
| **EMG CH1 – CH4** | `GPIO 1`, `GPIO 2`, `GPIO 4`, `GPIO 5` | ADC1, độ phân giải 12-bit, suy hao `11 dB` (`~0–3.1 V`) |
| **I2C PCA9685** | `SDA = GPIO 8`, `SCL = GPIO 9` | Địa chỉ mặc định `0x40`, xung nhịp `100 kHz` |
| **FSR400 (Cái, Trỏ, Giữa, Lòng bàn tay)** | `GPIO 6`, `GPIO 7`, `GPIO 11`, `GPIO 12` | `ADC1`/`ADC2`, 12-bit, `11 dB`; ngưỡng ngắt `80%` (`3276/4095`) duy trì `20 ms` |
| **5 Servo ngón tay (PCA9685)** | `CH0` (Cái), `CH2` (Trỏ), `CH4` (Giữa), `CH6` (Áp út), `CH9` (Út) | PWM `50 Hz`, giới hạn xung `125–485` |

> **Lưu ý phần cứng:** Nguồn `6 V` cho 5 servo được tách qua mạch Buck LM2596 riêng và nối chung mass (GND) để hạn chế sụt áp và xung nhiễu động cơ lọt vào đường tín hiệu EMG.

### Vị trí dán điện cực sEMG (Electrode Placement)

| Mặt trước cẳng tay (Nhóm cơ gấp) | Mặt sau cẳng tay (Nhóm cơ duỗi & tham chiếu) |
| :---: | :---: |
| ![Vị trí dán điện cực mặt trước](docs/image/electrode_front.jpg) | ![Vị trí dán điện cực mặt sau](docs/image/electrode_back.jpg) |

---

## Cấu trúc thư mục

```text
NCKH_EMG/
├── firmware/
│   ├── emg_4ch_logger_v1_4/
│   │   └── emg_4ch_logger_v1_4.ino               # Firmware DAQ 4 kênh (1 kHz -> boxcar 20 ms -> 100 Hz qua Serial)
│   ├── emg_ei_inference_v3/
│   │   └── emg_ei_inference_v3.ino               # Firmware suy luận Edge Impulse (1000 ms) + vote 3/5 + 5 servo mượt + bảo vệ lực FSR400
│   ├── test_5servo/
│   │   └── test_5servo.ino                       # Sketch kiểm thử từng kênh/góc servo qua Serial
│   └── library/
│       └── more_cut_add_data_grip_inferencing.zip # Thư viện Edge Impulse SDK đóng gói cho Arduino IDE
├── logger/
│   ├── main.py                                   # Ứng dụng Desktop EMG Logger (PySide6 + PySerial + QC)
│   ├── requirements.txt                          # Thư viện Python cho Logger
│   └── custom_gestures.json                      # Danh sách cử chỉ bổ sung do người dùng thêm
├── Dataset/
│   ├── README.md                                 # Quy ước thư mục và định dạng dữ liệu mẫu
│   ├── S01/                                      # Dữ liệu mẫu đối tượng S01 (bao gồm metadata.json + raw/*.csv)
│   └── S02/                                      # Dữ liệu mẫu đối tượng S02
├── docs/
│   ├── 27-SV-2026-VT2_final.pdf                  # Báo cáo tổng kết đề tài NCKH SV (64 trang + phụ lục)
│   ├── Datasheet Muscle Sensor v3.pdf            # Tài liệu kỹ thuật cảm biến Muscle Sensor v3
│   ├── ESP32-S3-N16R8_User_Guide.pdf             # Tài liệu hướng dẫn phần cứng ESP32-S3 N16R8
│   └── image/                                    # Ảnh vị trí dán điện cực (electrode_front.jpg, electrode_back.jpg)
├── LICENSE
└── README.md
```

---

## Mô hình TinyML & Kết quả thực nghiệm

### Cấu hình chuỗi xử lý & Huấn luyện (Edge Impulse)

| Thành phần | Thông số cấu hình |
| :--- | :--- |
| **Dữ liệu huấn luyện cuối (Báo cáo)** | 1 đối tượng, 5 phiên đo, 5 lớp (`Power_grip`, `pinch`, `point`, `rest`, `thumb_extension`) |
| **Quy mô tập đã cắt pha ổn định** | 431 mẫu (`22p45s`): Train 342 mẫu (`18p07s`, tách 20% Validation) / Test 89 mẫu (`4p38s`), chia theo trial độc lập (~80/20); 7.640 cửa sổ train |
| **Cửa sổ phân tích** | `1000 ms` (`100 mẫu` @ `100 Hz`), bước trượt `100 ms`, zero-pad enabled, 4 trục `CH1–CH4` |
| **Khối DSP (Spectral Analysis)** | Lọc thông cao bậc 6 (`fc = 2 Hz`), FFT `128` điểm, logarit phổ, chồng lấn khung FFT → **268 đặc trưng/cửa sổ** |
| **Mạng nơ-ron (Classifier)** | MLP `268 → Dense(64) → Dense(32) → 5` (`float32`), `100 epochs`, `lr = 0.001`, `batch size = 32`, `auto-weight classes` |
| **Hậu xử lý trên ESP32-S3** | Ngưỡng tin cậy `≥ 0.80` + Bỏ phiếu đa số `3/5` kết quả liên tiếp |

### Kết quả đánh giá

- **Trên tập kiểm định (Edge Impulse Validation):**
  - **Accuracy:** `89.7%` | **Loss:** `0.26` | **ROC-AUC:** `0.99` | **Weighted Precision / Recall / F1:** `0.90`

| Lớp cử chỉ | Tỷ lệ nhận dạng đúng (Validation) | F1-score (Validation) | Kết quả chạy thật trên thiết bị (10 lần/cử chỉ) |
| :--- | :---: | :---: | :---: |
| **`rest`** | 100.0% | 1.00 | 10 / 10 (100%) |
| **`pinch`** | 98.8% | 0.99 | 10 / 10 (100%) |
| **`Power_grip`** | 89.9% | 0.87 | 10 / 10 (100%) |
| **`point`** | 78.5% | 0.85 | 9 / 10 (90%) |
| **`thumb_extension`** | 80.7% | 0.77 | 9 / 10 (90%) |
| **Tổng / Trung bình** | **89.7%** | **0.90 (Weighted)** | **48 / 50 (96%) — Độ trễ TB ~350 ms** |

- **Kiểm thử phản hồi lực FSR400:** Khi nắm vật thể hình trụ với cử chỉ `POWER_GRIP`, hệ thống phát hiện lực nén chạm ngưỡng `≥ 80%` thang đo ADC (`3276/4095`, duy trì `20 ms`) và tự động ngắt servo đang gập tại ngón/lòng bàn tay, giữ chắc vật thể không gây quá tải động cơ và nhả khớp khi về `REST`.

---

## Hướng dẫn cài đặt và sử dụng

### Yêu cầu môi trường
- **Phần cứng:** ESP32-S3 DevKitC N16R8, 4x Muscle Sensor v3, PCA9685, 5x Servo MG90S, nguồn tách nhánh.
- **Phần mềm nhúng:** Arduino IDE 2.x, gói board `esp32` by Espressif Systems, thư viện `Adafruit PWM Servo Driver Library`.
- **Phần mềm thu dữ liệu:** Python 3.10+.

### Bước 1: Chạy phần mềm thu dữ liệu (`EMG Logger`)

1. Nạp firmware DAQ 4 kênh trong [emg_4ch_logger_v1_4.ino](firmware/emg_4ch_logger_v1_4/emg_4ch_logger_v1_4.ino) lên ESP32-S3 (`GPIO 1, 2, 4, 5`, đồng bộ trực tiếp với cấu hình trong `logger/main.py`).
2. Cài đặt thư viện Python và khởi chạy Logger:
   ```bash
   pip install -r logger/requirements.txt
   python logger/main.py
   ```
3. Chọn cổng COM (`921600 baud`) → bấm **Connect** → chạy **TEST PHẦN CỨNG** (nắm chặt tay theo hướng dẫn trên màn hình, không lưu file) để kiểm tra mức nền, đáp ứng co cơ và đường truyền trước khi bấm **START** ghi dataset vào `Dataset/`.

### Bước 2: Cài thư viện TinyML & Nạp firmware suy luận

1. Trong Arduino IDE, chọn **Sketch → Include Library → Add .ZIP Library...** và trỏ tới [more_cut_add_data_grip_inferencing.zip](firmware/library/more_cut_add_data_grip_inferencing.zip).
2. Cấu hình board trong **Tools**:
   - **Board:** `ESP32S3 Dev Module`
   - **USB CDC On Boot:** `Enabled`
   - **PSRAM:** `OPI PSRAM`
3. Mở [emg_ei_inference_v3.ino](firmware/emg_ei_inference_v3/emg_ei_inference_v3.ino) (đã tích hợp sẵn `#include <more_cut_add_data_grip_inferencing.h>` khớp với thư viện `.zip` trong `firmware/library/`, điều khiển servo mượt, trình tự an toàn ngón cái và cảm biến lực FSR400) rồi tiến hành **Verify / Upload**.
4. Mở Serial Monitor ở tốc độ `115200 baud` để theo dõi log kết quả phân loại, giá trị 4 kênh EMG và 4 kênh cảm biến lực FSR400 theo thời gian thực.

---

## Quy ước dữ liệu (Data Protocol)

- **Giao thức Serial (đầu ra firmware DAQ):**
  ```text
  SEQ,TIME_US,CH1,CH2,CH3,CH4
  ```
  *(Hoặc `CH1..CH5` đối với cấu hình 5 kênh; giá trị ADC 12-bit trong khoảng `0–4095`, tần số xuất `100 Hz`.)*
- **Cấu trúc mỗi lần đo (1 trial = 8 giây):**
  - `0–2 s` (**Rest**): Thả lỏng hoàn toàn, lấy mức nền và nhiễu nghỉ.
  - `2–3 s` (**Cue**): Hiển thị tín hiệu chuẩn bị → ghi marker `cue_on_us`.
  - `3–6 s` (**Hold**): Giữ cử chỉ ổn định → ghi `hold_start_us` và `hold_end_us` theo đồng hồ `micros()` của ESP32-S3.
  - `6–8 s` (**Relax**): Thả lỏng hồi phục cơ.
- **Nguyên tắc chia tập dữ liệu:** Chia `train / validation / test` theo **trial hoặc session độc lập**, không cắt/trộn ngẫu nhiên các cửa sổ trượt chồng lấn để tránh rò rỉ dữ liệu (data leakage). Xem thêm [Dataset/README.md](Dataset/README.md).

---

## Hạn chế hiện tại & Hướng phát triển

- **Quy mô dữ liệu & thử nghiệm:** Dữ liệu đánh giá mô hình cuối hiện thu trên 1 đối tượng có bàn tay nguyên vẹn (chưa đánh giá khả năng tổng quát hóa liên người dùng / cross-subject và chưa thử nghiệm trên người cụt chi thực tế).
- **Đặc trưng tín hiệu đầu vào:** Muscle Sensor v3 xuất đường bao biên độ (đã chỉnh lưu và làm mượt tương tự), nên thông tin phổ tần số cao bị suy giảm so với tín hiệu sEMG thô (`20–450 Hz`).
- **Bậc tự do cơ khí:** Bản hiện tại điều khiển độc lập 5 ngón tay, chưa tích hợp cơ cấu gập/xoay cổ tay.
- **Hướng phát triển tiếp theo:**
  - Tăng số kênh EMG lên `6–8` kênh, thu dữ liệu đa đối tượng và khảo sát đặt điện cực kết hợp cả nhóm cơ gập/duỗi.
  - Bổ sung cơ cấu gập/duỗi cổ tay dùng servo mô-men xoắn lớn hơn và thêm các lớp cử chỉ cổ tay (`WRIST_FLEX`, `WRIST_EXT`).
  - Lượng tử hóa mô hình sang `int8` và tối ưu độ trễ chuyển tiếp cửa sổ dưới `350 ms`.

---

## Nhóm thực hiện & Tài liệu tham khảo

- **Đề tài:** Thiết kế và thi công cánh tay robot cho người khuyết tật dưới khuỷu tay, điều khiển bằng tín hiệu cơ (EMG) với khả năng điều khiển độc lập từng ngón tay, cổ tay và lực nắm (`27-SV-2026-VT2`).
- **Giảng viên hướng dẫn:** ThS. Lê Chu Khẩn
- **Nhóm sinh viên thực hiện:** Lê Quang (Chủ trì), Nguyễn Cao Quốc Huy, Trần Phúc Thịnh, Nguyễn Đình Vũ, Lê Khánh Duy — Khoa Viễn Thông 2, Học viện Công nghệ Bưu chính Viễn thông (Cơ sở TP.HCM).

**Tài liệu chính trong repo:**
- [Báo cáo tổng kết đề tài (PDF)](docs/27-SV-2026-VT2_final.pdf)
- [Datasheet Muscle Sensor v3](docs/Datasheet%20Muscle%20Sensor%20v3.pdf)
- [ESP32-S3 N16R8 User Guide](docs/ESP32-S3-N16R8_User_Guide.pdf)

**Tham khảo khoa học & kỹ thuật:**
1. H. J. Hermens et al., *"Development of recommendations for SEMG sensors and sensor placement procedures (SENIAM)"*, J. Electromyogr. Kinesiol., 2000.
2. B. Hudgins, P. Parker, and R. N. Scott, *"A new strategy for multifunction myoelectric control"*, IEEE Trans. Biomed. Eng., 1993.
3. K. Englehart and B. Hudgins, *"A robust, real-time control scheme for multifunction myoelectric control"*, IEEE Trans. Biomed. Eng., 2003.
4. S. Hymel et al., *"Edge Impulse: An MLOps platform for tiny machine learning"*, arXiv:2212.03332, 2022.

---

## Giấy phép (License)

- Mã nguồn firmware tự phát triển, ứng dụng `EMG Logger` (Python/PySide6) và tài liệu dự án được phát hành theo giấy phép [MIT License](LICENSE).
- Thư viện C++ SDK đóng gói tại `firmware/library/more_cut_add_data_grip_inferencing.zip` được xuất từ Edge Impulse Studio và tuân theo điều khoản dịch vụ (Terms of Service) của Edge Impulse.
