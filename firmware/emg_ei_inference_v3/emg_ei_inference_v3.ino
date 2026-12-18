/*
  emg_ei_inference_v3.ino
  EMG 4 kênh (GPIO 1,2,4,5) -> Edge Impulse more_cut_add_data_grip (100 Hz, cửa sổ 1000 ms)
  -> PCA9685 -> 5 servo        Board: ESP32-S3

  Tiền xử lý GIỐNG logger v1.4 (đúng như lúc thu data):
   - ADC 1 kHz, trung bình trượt 20 ms mỗi kênh, xuất 100 Hz (mỗi 10 ms 1 mẫu)

  Kiến trúc:
   - Core 0: samplingTask đọc ADC 1 kHz, lọc, ghi mẫu 100 Hz vào ring buffer
   - Core 1: loop() cứ 100 ms copy 1 cửa sổ, chạy run_classifier, vote 3/5, điều khiển servo
             (servoUpdate() được gọi mỗi 10 ms để các ngón di chuyển mượt, không chặn)

  Điều khiển servo:
   - Mỗi động tác có góc riêng cho từng ngón (bảng POSES, lấy từ bản serial_pose_control_fsr2 đã chạy
     trên tay thật). Góc 0°..180° được quy đổi tuyến tính sang xung SERVOMIN..SERVOMAX (125..485).
   - Vào power_grip: ngón cái (ch0) đi chậm hơn các ngón khác để đè lên sau.
   - point -> power_grip: ngón cái mở 170 -> ngón trỏ ch2 thụt vào -> ngón cái áp xuống sau cùng.
   - Rời power_grip (sang rest/point/pinch/thumb): 3 bước để không bị kẹt
       1) ngón cái (ch0) mở về 170 trước
       2) các ngón khác (ch2,4,6,9) đi tới góc của động tác mới, ngón cái vẫn giữ ở 170
       3) các ngón khác tới đích rồi ngón cái mới gập về góc của động tác mới
         (vd powergrip -> point: ch0 mở 170 -> ch2 duỗi lên 170 -> ch0 gập về 75)

  Chống kẹt/cháy servo bằng FSR400 (ngưỡng 80% thang ADC 12-bit = 3276):
   - FSR ngón (cái/trỏ/giữa) vượt ngưỡng 2 chu kỳ (~20 ms) liên tiếp -> chỉ ngón đó dừng.
   - FSR lòng bàn tay vượt ngưỡng -> dừng TẤT CẢ servo.
   - Chỉ dừng khi ngón đang di chuyển theo chiều GẬP; đang mở ra (nhả vật) thì không bị chặn.
   - Trạng thái dừng được GIỮ cho tới khi EMG đổi sang tư thế KHÁC (EMG lặp lại cùng tư thế
     mỗi 100 ms không làm servo nhả ra rồi đẩy lại vào vật).
   - Ngón áp út / út (ch6, ch9) không có FSR riêng, chỉ được bảo vệ gián tiếp qua FSR lòng bàn tay.

  !!! Kiểm tra các chỗ CẢNH BÁO / TODO trước khi nạp !!!
*/
#include <more_cut_add_data_grip_inferencing.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <strings.h>

// ================== CẤU HÌNH ==================
#define ENABLE_SERVO 1               // 0 = chỉ in Serial để test model, 1 = bật servo

// CH1..CH4 = GPIO 1,2,4,5 (đều là ADC1 của ESP32-S3).
// CẢNH BÁO: thứ tự này PHẢI trùng với thứ tự kênh trong file logger lúc thu data để train model.
const uint8_t EMG_PINS[4] = {1, 2, 4, 5};

// CẢNH BÁO I2C: ESP32-S3 KHÔNG có GPIO22. Mặc định dùng SDA=8, SCL=9 (hợp lệ, không trùng EMG).
// Phải đấu dây PCA9685 vào đúng 2 chân này. Nếu board/dây của bạn đang dùng chân khác thì đổi ở đây.
const int PCA_SDA = 8;
const int PCA_SCL = 9;
const uint8_t PCA_ADDR = 0x40;

const int INFER_STRIDE_MS = 100;     // giống Window increase trong Edge Impulse
const float CONF_MIN = 0.80f;        // dưới ngưỡng này coi như "không chắc"
const int VOTE_N = 5;                // vote 3/5 kết quả gần nhất
const int VOTE_NEED = 3;
const int UNCERTAIN_NEED = 5;        // uncertain liên tiếp 5/5 lần vote (~0,5 s) -> coi là rest

// --- CẤU HÌNH DẢI XUNG CHO MG90S (giữ đúng cách quy đổi của bản FSR đã chạy trên tay thật) ---
// Góc MIN_ANGLE..MAX_ANGLE (0°..180°) quy đổi tuyến tính sang xung SERVOMIN..SERVOMAX.
#define SERVO_FREQ 50
#define SERVOMIN  125  // xung ứng với MIN_ANGLE
#define SERVOMAX  485  // xung ứng với MAX_ANGLE

const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;

// Kênh PCA9685 của 5 ngón. Thứ tự phần tử 0..4: {cái, trỏ, giữa, áp út, út}
// PHẢI trùng thứ tự góc trong bảng POSES bên dưới.
const uint8_t SERVO_CH[5] = {0, 2, 4, 6, 9};

// Bảng tư thế: góc (độ) của từng ngón theo thứ tự: cái(ch0), trỏ(ch2), giữa(ch4), áp út(ch6), út(ch9)
// Model more_cut_add_data_grip có 5 nhãn: Power_grip, pinch, point, rest, thumb_extension (so khớp không phân biệt hoa/thường).
// Thứ tự trong mảng PHẢI khớp enum PoseId bên dưới.
struct Pose { const char* label; int angle[5]; };
enum PoseId { POSE_REST = 0, POSE_POWER_GRIP, POSE_PINCH, POSE_POINT, POSE_THUMB, POSE_COUNT };
const Pose POSES[] = {
  //  label              cái  trỏ  giữa  áp út  út
  {"rest",            {150, 155,  60,  160,  60}},   // home / rest
  {"power_grip",      { 75,  20, 180,   20, 180}},
  {"pinch",           {100,  70,  45,  170,  55}},
  {"point",           { 75, 180, 160,   20, 180}},
  {"thumb_extension", {180,  20, 180,   20, 180}},
};
const int N_POSES = sizeof(POSES) / sizeof(POSES[0]);
static_assert(sizeof(POSES) / sizeof(POSES[0]) == POSE_COUNT, "POSES phai khop enum PoseId");

// Tốc độ di chuyển (độ/giây) - chỉnh ở đây nếu cần
const float FINGER_SPEED     = 300.0f;   // các ngón bình thường
const float THUMB_GRIP_SPEED = 150.0f;   // ngón cái (ch0) khi vào power_grip: chậm hơn để đè lên sau
const int   THUMB_OPEN_ANGLE = 170;      // góc ngón cái mở hoàn toàn (mở trước khi rời power_grip)
const uint32_t SERVO_UPDATE_MS = 10;     // chu kỳ cập nhật servo (đồng thời là chu kỳ đọc FSR)

// ---- FSR400 chống kẹt/cháy servo ----
// Thứ tự: 0 = cái, 1 = trỏ, 2 = giữa, 3 = lòng bàn tay. Cảm biến 0..2 ứng với servo cùng chỉ số.
// Đấu mỗi cảm biến: 3V3 --- FSR --- (chân ADC) --- điện trở 10 kΩ --- GND (bóp mạnh -> điện áp cao).
// CẢNH BÁO: comment trong serial_pose_control_fsr2 ghi giữa = GPIO10, lbt = GPIO11 nhưng mảng chân là
// {6, 7, 11, 12}; ở đây theo mảng. Kiểm tra lại dây thực tế (GPIO 11, 12 thuộc ADC2: dùng được khi không bật WiFi).
const int FSR_COUNT = 4;
const uint8_t FSR_PINS[FSR_COUNT] = {6, 7, 11, 12};
const char* FSR_NAMES[FSR_COUNT]  = {"cai", "tro", "giua", "lbt"};
const int FSR_FINGERS = 3;                       // 3 cảm biến đầu là ngón, cảm biến thứ 4 là lòng bàn tay
const int FSR_PALM = 3;
const int ADC_MAX = 4095;
const int FSR_THRESHOLD = (ADC_MAX * 80) / 100;  // 80% = 3276
const int FSR_SAMPLES = 4;                       // trung bình 4 lần đọc mỗi chu kỳ để đỡ nhiễu
const int FSR_HITS_NEED = 2;                     // phải vượt ngưỡng 2 chu kỳ liên tiếp (~20 ms)

// ================== BIẾN TOÀN CỤC ==================
constexpr int AXES = EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;  // = 4 (đã kiểm tra trong model_metadata.h)
constexpr int N_SAMPLES = EI_CLASSIFIER_RAW_SAMPLE_COUNT;  // = 100 mẫu (1000 ms @100 Hz, lấy từ model_metadata.h)

// Bộ lọc giống logger v1.4
constexpr uint16_t WINDOW_N = 20;   // trung bình trượt 20 mẫu @1 kHz = 20 ms
constexpr uint16_t OUT_DIV  = 10;   // 1000 Hz / 10 = 100 Hz

static_assert(EI_CLASSIFIER_FREQUENCY == 100, "Model phai chay 100 Hz");
static_assert(AXES == 4, "Model phai co dung 4 truc CH1..CH4");

static float ring[N_SAMPLES][AXES];
static float features[N_SAMPLES * AXES];
// Giá trị mẫu mới nhất (đã lọc) của kênh c, in kèm các dòng log
static inline int lastCh(int c) { return (int)features[(N_SAMPLES - 1) * AXES + c]; }
static volatile uint32_t headIdx = 0;      // vị trí sẽ ghi tiếp theo = mẫu cũ nhất
static volatile uint32_t filled = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static int votes[VOTE_N];
static int voteIdx = 0;
static int currentPose = -1;

// Trạng thái servo (di chuyển dần tới góc đích, không chặn)
static float    curAngle[5];               // góc hiện tại
static int      tgtAngle[5];               // góc đích
static float    spd[5];                    // tốc độ từng ngón (độ/giây)
static int      lastPulse[5] = {-1, -1, -1, -1, -1};
static bool     thumbOpening = false;      // đang chờ ngón cái mở về THUMB_OPEN_ANGLE
static bool     thumbWaiting = false;      // ngón cái đã mở, đang đợi các ngón khác tới đích rồi mới gập
static int      pendingPose = -1;          // động tác sẽ chạy sau khi ngón cái đã mở
static uint32_t lastServoUs = 0;
static bool     seqInterrupted = false;    // trình tự ngón cái bị FSR ngắt giữa chừng

static bool     blocked[5] = {false, false, false, false, false};   // servo đã bị FSR dừng
static int      closeDir[5];                                         // chiều gập của từng ngón (+1 / -1)
static int      fsrVal[FSR_COUNT];
static int      fsrHits[FSR_COUNT] = {0, 0, 0, 0};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

// ================== LẤY MẪU 1 kHz + LỌC + XUẤT 100 Hz (core 0) ==================
void samplingTask(void*) {
  static uint16_t win[AXES][WINDOW_N];   // 20 mẫu gần nhất mỗi kênh
  static uint32_t sum[AXES] = {0, 0, 0, 0};
  uint16_t wHead = 0, wFilled = 0, sinceEmit = 0;
  float s[AXES];
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));          // 1 kHz (tick FreeRTOS Arduino-ESP32 = 1 ms)
    for (int i = 0; i < AXES; i++) {
      uint16_t v = (uint16_t)analogRead(EMG_PINS[i]);
      sum[i] += v;
      sum[i] -= win[i][wHead];
      win[i][wHead] = v;
    }
    wHead = (wHead + 1) % WINDOW_N;
    if (wFilled < WINDOW_N) wFilled++;
    sinceEmit++;

    if (wFilled == WINDOW_N && sinceEmit >= OUT_DIV) {   // mỗi 10 ms ra 1 mẫu 100 Hz
      sinceEmit = 0;
      for (int i = 0; i < AXES; i++)
        s[i] = (float)((sum[i] + WINDOW_N / 2) / WINDOW_N);   // làm tròn như logger
      portENTER_CRITICAL(&mux);
      memcpy(ring[headIdx], s, sizeof(s));
      headIdx = (headIdx + 1) % N_SAMPLES;
      if (filled < N_SAMPLES) filled++;
      portEXIT_CRITICAL(&mux);
    }
  }
}

// ================== SERVO ==================
// Ghi góc ra PCA9685 (kẹp trong MIN_ANGLE..MAX_ANGLE, chỉ ghi khi xung thay đổi để đỡ tải I2C)
void writeServo(int i, float angle) {
#if ENABLE_SERVO
  float a = constrain(angle, (float)MIN_ANGLE, (float)MAX_ANGLE);
  int pulse = SERVOMIN + (int)lroundf((a - MIN_ANGLE) * (SERVOMAX - SERVOMIN) / (float)(MAX_ANGLE - MIN_ANGLE));
  if (pulse == lastPulse[i]) return;
  lastPulse[i] = pulse;
  pwm.setPWM(SERVO_CH[i], 0, pulse);
#endif
}

// Đặt đích + tốc độ cho cả 5 ngón theo động tác p
void setTargets(int p) {
  for (int i = 0; i < 5; i++) {
    tgtAngle[i] = POSES[p].angle[i];
    spd[i] = FINGER_SPEED;
  }
  if (p == POSE_POWER_GRIP) spd[0] = THUMB_GRIP_SPEED;   // ngón cái chậm hơn, đè lên sau
}

// Khởi tạo: đặt thẳng về tư thế rest (không di chuyển dần)
void initServos() {
#if ENABLE_SERVO
  for (int i = 0; i < 5; i++) {
    curAngle[i] = POSES[POSE_REST].angle[i];
    tgtAngle[i] = POSES[POSE_REST].angle[i];
    spd[i] = FINGER_SPEED;
    writeServo(i, curAngle[i]);
  }
  thumbOpening = false;
  thumbWaiting = false;
  seqInterrupted = false;
  pendingPose = -1;
  for (int i = 0; i < 5; i++) blocked[i] = false;
  lastServoUs = micros();
#endif
}

// Gọi đều đặn (mỗi ~10 ms): đưa từng ngón tới góc đích theo tốc độ của nó
void servoUpdate() {
#if ENABLE_SERVO
  uint32_t now = micros();
  float dt = (now - lastServoUs) / 1000000.0f;
  lastServoUs = now;
  if (dt > 0.1f) dt = 0.1f;               // tránh nhảy lớn nếu loop bị chặn lâu

  for (int i = 0; i < 5; i++) {
    if (blocked[i]) continue;                 // đã bị FSR dừng -> giữ nguyên vị trí
    float diff = tgtAngle[i] - curAngle[i];
    float step = spd[i] * dt;
    if (fabsf(diff) <= step) curAngle[i] = tgtAngle[i];
    else curAngle[i] += (diff > 0 ? step : -step);
    writeServo(i, curAngle[i]);
  }

  // Bước 1 xong: ngón cái đã mở -> cho các ngón khác đi tới góc động tác mới,
  // ngón cái vẫn giữ ở 170 để không cản
  if (thumbOpening && fabsf(curAngle[0] - THUMB_OPEN_ANGLE) < 0.5f) {
    thumbOpening = false;
    if (pendingPose >= 0) {
      setTargets(pendingPose);
      tgtAngle[0] = THUMB_OPEN_ANGLE;
      thumbWaiting = true;
    }
  }

  // Bước 2 xong: các ngón khác đã tới đích (hoặc đã bị FSR dừng) -> ngón cái mới gập về góc của động tác mới
  if (thumbWaiting) {
    bool done = true;
    for (int i = 1; i < 5; i++)
      if (!blocked[i] && curAngle[i] != (float)tgtAngle[i]) done = false;
    if (done) {
      thumbWaiting = false;
      tgtAngle[0] = POSES[pendingPose].angle[0];
      pendingPose = -1;
    }
  }
#endif
}

void applyPose(int p) {
  // Cùng tư thế đang giữ -> không làm gì. Nếu FSR đã dừng servo thì trạng thái dừng được GIỮ
  // cho tới khi EMG đổi sang tư thế khác (tránh đẩy lại vào vật 10 lần/giây).
  if (p < 0 || p == currentPose) return;
  int prev = currentPose;
  currentPose = p;

#if ENABLE_SERVO
  // Tư thế mới -> nhả trạng thái dừng do FSR (nếu vẫn đang bóp mạnh theo chiều gập thì sẽ bị dừng lại ngay)
  for (int i = 0; i < 5; i++) blocked[i] = false;
  for (int i = 0; i < FSR_COUNT; i++) fsrHits[i] = 0;

  // Cần trình tự "ngón cái mở trước -> các ngón khác -> ngón cái vào sau" khi:
  //  - rời power_grip sang động tác khác
  //  - point -> power_grip (ngón trỏ đang duỗi phải thụt vào trước khi ngón cái áp xuống)
  //  - đang giữa trình tự đó (hoặc trình tự bị FSR ngắt) mà có động tác mới tới
  bool pointToGrip = (prev == POSE_POINT && p == POSE_POWER_GRIP);
  bool sequence = pointToGrip || seqInterrupted ||
                  (p != POSE_POWER_GRIP && (prev == POSE_POWER_GRIP || thumbOpening || thumbWaiting));
  seqInterrupted = false;

  if (sequence) {
    // Bước 1: ngón cái mở về 170, các ngón khác đứng yên chờ
    // Bước 2: các ngón khác đi tới đích (ngón cái vẫn ở 170)
    // Bước 3: các ngón khác tới đích rồi ngón cái mới gập về góc động tác mới
    //         (nếu đích là power_grip thì ngón cái đi chậm để đè lên sau)
    thumbOpening = true;
    thumbWaiting = false;
    pendingPose = p;
    for (int i = 1; i < 5; i++) tgtAngle[i] = (int)lroundf(curAngle[i]);   // giữ nguyên vị trí hiện tại
    tgtAngle[0] = THUMB_OPEN_ANGLE;
    spd[0] = FINGER_SPEED;
  } else if (p == POSE_POWER_GRIP) {
    // Vào power_grip từ rest/pinch/thumb: các ngón đi bình thường, ngón cái chậm hơn
    thumbOpening = false;
    thumbWaiting = false;
    pendingPose = -1;
    setTargets(p);
  } else {
    setTargets(p);
  }
#endif
  Serial.printf("POSE: %s|kênh 1: %d| kênh 2: %d| kênh 3: %d| kênh 4: %d\n",
                POSES[p].label, lastCh(0), lastCh(1), lastCh(2), lastCh(3));
}

// ================== FSR ==================
// Ngón i đang di chuyển theo chiều GẬP (chiều đi từ rest -> power_grip)?
bool isClosing(int i) {
  float d = tgtAngle[i] - curAngle[i];
  if (fabsf(d) < 0.5f) return false;
  return ((d > 0) ? 1 : -1) == closeDir[i];
}

void stopServo(int i) {
  blocked[i] = true;
  tgtAngle[i] = (int)lroundf(curAngle[i]);
  // Nếu ngón này nằm trong trình tự ngón cái thì trình tự vẫn chạy (servoUpdate coi ngón bị dừng là "đã tới đích")
}

void stopAllServos() {
  if (thumbOpening || thumbWaiting) seqInterrupted = true;
  thumbOpening = false;
  thumbWaiting = false;
  pendingPose = -1;
  for (int i = 0; i < 5; i++) stopServo(i);
}

void readFsr() {
  for (int i = 0; i < FSR_COUNT; i++) {
    long sum = 0;
    for (int k = 0; k < FSR_SAMPLES; k++) sum += analogRead(FSR_PINS[i]);
    fsrVal[i] = (int)(sum / FSR_SAMPLES);
    if (fsrVal[i] >= FSR_THRESHOLD) { if (fsrHits[i] < 100) fsrHits[i]++; }
    else fsrHits[i] = 0;
  }
}

void fsrCheck() {
  readFsr();

#if ENABLE_SERVO
  // Lòng bàn tay: dừng tất cả (chỉ khi có ngón đang gập)
  if (fsrHits[FSR_PALM] >= FSR_HITS_NEED) {
    bool anyClosing = false;
    for (int i = 0; i < 5; i++) if (!blocked[i] && isClosing(i)) anyClosing = true;
    if (anyClosing) {
      stopAllServos();
      Serial.printf("!!! FSR lbt=%d -> DUNG TAT CA SERVO (giu cho toi khi EMG doi tu the)\n", fsrVal[FSR_PALM]);
      return;
    }
  }

  // Ngón: dừng riêng ngón đó
  for (int i = 0; i < FSR_FINGERS; i++) {
    if (!blocked[i] && fsrHits[i] >= FSR_HITS_NEED && isClosing(i)) {
      stopServo(i);
      Serial.printf("!!! FSR %s=%d -> DUNG ngon %s\n", FSR_NAMES[i], fsrVal[i], FSR_NAMES[i]);
    }
  }
#endif
}

int poseIndexOf(const char* label) {
  for (int i = 0; i < N_POSES; i++)
    if (strcasecmp(label, POSES[i].label) == 0) return i;
  return -1;
}

// ================== SETUP / LOOP ==================
void setup() {
  Serial.begin(115200);
  delay(1500);                           // chờ cổng Serial/USB sẵn sàng
  Serial.println("setup bat dau");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);        // phải giống firmware thu data
  for (int r = 0; r < 50; r++)           // warm-up ADC giống logger
    for (int i = 0; i < AXES; i++) analogRead(EMG_PINS[i]);
  for (int r = 0; r < 20; r++)           // warm-up ADC cho FSR
    for (int i = 0; i < FSR_COUNT; i++) analogRead(FSR_PINS[i]);

  // Chiều gập của từng ngón = chiều đi từ rest -> power_grip
  for (int i = 0; i < 5; i++)
    closeDir[i] = (POSES[POSE_POWER_GRIP].angle[i] > POSES[POSE_REST].angle[i]) ? 1 : -1;
  Serial.printf("FSR: cai=GPIO%d tro=GPIO%d giua=GPIO%d lbt=GPIO%d, nguong=%d\n",
                FSR_PINS[0], FSR_PINS[1], FSR_PINS[2], FSR_PINS[3], FSR_THRESHOLD);

#if ENABLE_SERVO
  Wire.begin(PCA_SDA, PCA_SCL);
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() == 0) {
    Serial.println("PCA9685 OK");
  } else {
    Serial.printf("KHONG THAY PCA9685 (SDA=%d, SCL=%d) - kiem tra day va chan I2C\n", PCA_SDA, PCA_SCL);
  }
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);
  initServos();                                         // bắt đầu ở tư thế rest (home)
#endif

  for (int i = 0; i < VOTE_N; i++) votes[i] = -1;

  Serial.printf("Model: %d mau x %d truc, %d Hz, %d nhan\n",
                N_SAMPLES, AXES, (int)EI_CLASSIFIER_FREQUENCY, (int)EI_CLASSIFIER_LABEL_COUNT);
  xTaskCreatePinnedToCore(samplingTask, "sampling", 4096, nullptr, 3, nullptr, 0);
}

void loop() {
  // Cập nhật chuyển động servo mỗi 10 ms (độc lập với nhịp inference 100 ms)
  static uint32_t lastServo = 0;
  if (millis() - lastServo >= SERVO_UPDATE_MS) {
    lastServo = millis();
    fsrCheck();        // đọc FSR trước, nếu vượt ngưỡng thì dừng ngay trước khi servo đi tiếp
    servoUpdate();
  }

  static uint32_t lastInfer = 0;
  if (millis() - lastInfer < INFER_STRIDE_MS) return;
  lastInfer = millis();
  if (filled < N_SAMPLES) return;        // chờ đủ 1 cửa sổ

  // Copy cửa sổ theo thứ tự cũ -> mới
  portENTER_CRITICAL(&mux);
  uint32_t h = headIdx;
  for (int i = 0; i < N_SAMPLES; i++)
    memcpy(&features[i * AXES], ring[(h + i) % N_SAMPLES], AXES * sizeof(float));
  portEXIT_CRITICAL(&mux);

  signal_t signal;
  numpy::signal_from_buffer(features, N_SAMPLES * AXES, &signal);
  ei_impulse_result_t result;
  if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) {
    Serial.println("run_classifier loi");
    return;
  }

  // Lớp có xác suất cao nhất
  int best = 0;
  for (size_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++)
    if (result.classification[i].value > result.classification[best].value) best = i;

  int pose = (result.classification[best].value >= CONF_MIN)
               ? poseIndexOf(result.classification[best].label) : -1;
  votes[voteIdx] = pose;
  voteIdx = (voteIdx + 1) % VOTE_N;

  // Vote đa số 3/5
  int winner = -1;
  for (int c = 0; c < N_POSES; c++) {
    int cnt = 0;
    for (int k = 0; k < VOTE_N; k++) if (votes[k] == c) cnt++;
    if (cnt >= VOTE_NEED) { winner = c; break; }
  }

  // Uncertain = nhãn không thuộc 5 động tác (vd "uncertain") hoặc độ tin cậy < CONF_MIN (votes = -1).
  // Nếu cả UNCERTAIN_NEED/VOTE_N lần vote gần nhất đều uncertain -> coi là rest.
  // Chưa đủ 5/5 thì vẫn giữ nguyên tư thế cũ.
  if (winner < 0) {
    int unc = 0;
    for (int k = 0; k < VOTE_N; k++) if (votes[k] == -1) unc++;
    if (unc >= UNCERTAIN_NEED) winner = POSE_REST;
  }

  Serial.printf("pred=%s (%.2f) | dsp=%dms cls=%dms |kênh 1: %d| kênh 2: %d| kênh 3: %d| kênh 4: %d |FSR cái: %d| trỏ: %d| giữa: %d| lbt: %d\n",
                result.classification[best].label, result.classification[best].value,
                (int)result.timing.dsp, (int)result.timing.classification,
                lastCh(0), lastCh(1), lastCh(2), lastCh(3),
                fsrVal[0], fsrVal[1], fsrVal[2], fsrVal[FSR_PALM]);

  applyPose(winner);                     // winner = -1 thì giữ nguyên tư thế cũ
}
