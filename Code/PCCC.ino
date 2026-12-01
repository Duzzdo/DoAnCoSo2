/* ESP32: giám sát gas, nhiệt độ và cháy; hiển thị LCD, điều khiển Blynk.
 * Ưu tiên: cháy > gas nguy hiểm > gas cảnh báo > nhiệt độ cao > bình thường. */

// ===================== BLYNK =====================
#define BLYNK_TEMPLATE_ID   "TMPL6-V8stCLG"
#define BLYNK_TEMPLATE_NAME "PCCC ESP32"
#define BLYNK_AUTH_TOKEN    "Token"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <DHT.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>

const char* WIFI_SSID = "TEN_WIFI";
const char* WIFI_PASS = "PASSWORD";

// ===================== CHÂN =====================
const int PIN_MQ2    = 34;  // Đọc analog (AO) của MQ-2
const int PIN_FLAME  = 32;  // Đọc tín hiệu số (DO) của cảm biến lửa
const int PIN_DHT    = 25;  // Chân DATA của DHT22
const int PIN_LED    = 4;   // LED đỏ báo động (D4)
const int PIN_BUZZER = 15;  // Còi báo động
const int PIN_PUMP   = 19;  // Relay IN1: bơm
const int PIN_FAN    = 18;  // Relay IN2: quạt
const int PIN_SERVO  = 5;   // Servo cửa
const int PIN_SDA    = 21;  // SDA của I2C (LCD)
const int PIN_SCL    = 22;  // SCL của I2C (LCD)

// Đảo giá trị nếu phần cứng phản ứng ngược.
const bool RELAY_ACTIVE_LOW  = false;
const bool BUZZER_ACTIVE_LOW = true;
const bool FLAME_ACTIVE_LOW  = true;
const bool LED_ACTIVE_LOW    = false;

// V9=0: W=base+400. V9>0: W=max(V9, base+150). D=W+800.
const int   GAS_DEFAULT_WARN  = 0;
const int   GAS_AUTO_MARGIN   = 400;   // Chế độ tự động: cảnh báo = mức nền + 400
const int   GAS_MIN_MARGIN    = 150;   // Chế độ tay: ngưỡng cảnh báo không được thấp hơn mức nền + 150 (thấp hơn sẽ báo suốt)
const int   GAS_DANGER_GAP    = 800;   // Ngưỡng NGUY HIỂM = ngưỡng cảnh báo + 800
const int   BASELINE_CAP      = 1800;  // Mức nền tối đa được ghi nhận (nếu MQ-2 kẹt ở mức rất cao thì coi là bất thường → báo động)
const int   GAS_HYST          = 250;   // Cảnh báo: hạ thấp hơn ngưỡng tối đa 250 đơn vị mới hết (tự giảm khi ngưỡng sát mức nền)
const int   GAS_DANGER_HYST   = 400;   // Nguy hiểm: hạ thấp hơn ngưỡng nguy hiểm 400 đơn vị mới hết
const unsigned long GAS_HOLD_MS = 3000; // Giữ báo động ít nhất 3 giây sau khi vượt ngưỡng
const float GAS_FILTER_ALPHA  = 0.25f; // Làm mượt nhanh (0-1): càng nhỏ càng mượt nhưng phản ứng càng chậm
const float GAS_SLOW_ALPHA    = 0.02f; // Trung bình chậm (khoảng 10 giây) để biết khi nào MQ-2 đã đứng giá trị
const int   GAS_FLAT_BAND     = 100;   // Gas nhanh và gas chậm lệch dưới 100 đơn vị thì coi là đã đứng giá trị (ổn định)
const unsigned long BEEP_ON_MS         = 100;   // Mỗi tiếng bíp dài 0,1 giây
const unsigned long GAS_BEEP_GAP_MS     = 120;  // Nghỉ giữa hai tiếng bíp gas
const unsigned long GAS_BEEP_PERIOD_MS  = 2000; // Chu kỳ bíp đôi gas
const unsigned long TEMP_BEEP_PERIOD_MS = 1000; // Chu kỳ bíp đơn nhiệt độ
const bool  LCD_WARMUP_DOT    = true;  // true = nháy 1 dấu chấm ở góc phải dòng 2 khi MQ-2 chưa ổn định (chưa báo gas)
const float TEMP_HIGH_C       = 40.0;  // Nhiệt độ cao (°C): từ mức này trở lên thì cảnh báo và bật quạt
const float TEMP_HYST         = 2.0;   // Độ trễ nhiệt độ (°C): xuống dưới 38°C mới hết cảnh báo nhiệt (quạt không bật tắt liên tục quanh 40)
const unsigned long MQ2_WARMUP_MS    = 120000; // Thời gian làm nóng TỐI THIỂU của MQ-2 (120 giây)
const unsigned long MQ2_SETTLE_MS    = 10000;  // Sau đó gas phải đứng giá trị liên tục 10 giây mới coi là MQ-2 đã ổn định
const unsigned long MQ2_MAX_WARMUP_MS = 180000; // Quá 3 phút thì luôn bật phát hiện gas (phòng khi có rò gas thật lúc khởi động)
const unsigned long FLAME_CONFIRM_MS = 300;    // Phải thấy lửa liên tục từng này ms mới xác nhận
const unsigned long FLAME_GAP_MS     = 250;    // Khoảng mất tín hiệu ngắn hơn mức này bị bỏ qua (lửa chập chờn)
const unsigned long FIRE_CLEAR_MS    = 5000;   // Hết thấy lửa 5 giây thì coi là đã tắt
const unsigned long PUMP_MAX_MS      = 60000;  // Bơm chạy liên tục tối đa 60 giây (bảo vệ bơm)
const bool  FAN_ON_FIRE       = true;          // true = quạt vẫn bật khi có cháy

const int DOOR_CLOSED_ANGLE = 80;       // Góc servo khi cửa đóng
const int DOOR_OPEN_ANGLE   = 0;      // Góc servo khi cửa mở
const bool DOOR_ENABLED     = true;   // Giữ false khi servo chưa sửa; đặt true sau khi thay servo

// ===================== BLYNK / THÔNG BÁO =====================
const unsigned long BLYNK_PUSH_MS  = 2000;    // Cứ 2 giây gửi dữ liệu cảm biến lên Blynk một lần
const unsigned long BLYNK_RETRY_MS = 15000;   // Giữa 2 lần thử nối lại cloud cách nhau ít nhất 15 giây
const unsigned long BLYNK_TRY_MS   = 1500;    // Mỗi lần thử nối chờ tối đa 1.5 giây (chỉ khi có WiFi mà cloud chưa vào được)
const unsigned long EVENT_MAX_AGE_MS = 300000; // Thông báo bị giữ lại lúc mất mạng chỉ gửi bù nếu chưa quá 5 phút
const unsigned long GAS_EVENT_COOLDOWN_MS  = 60000; // Không gửi lại thông báo gas cùng mức trong 60 giây
const unsigned long FIRE_EVENT_COOLDOWN_MS = 30000; // Không gửi lại thông báo cháy trong 30 giây

// ===================== TRẠNG THÁI =====================
enum State { ST_NORMAL, ST_WARN, ST_GAS, ST_FIRE };   // 4 trạng thái: bình thường, cảnh báo, gas nguy hiểm, cháy
State state = ST_NORMAL;                              // Trạng thái hiện tại

DHT dht(PIN_DHT, DHT22);                              // Đối tượng cảm biến DHT22
LiquidCrystal_I2C* lcd = nullptr;                     // Con trỏ LCD (tạo trong setup sau khi dò địa chỉ)
Servo doorServo;                                      // Đối tượng servo cửa

int   gasRaw = 0;                                     // Giá trị ADC gas mới nhất (chưa làm mượt)
float gasFilt = 0;                                    // Giá trị gas đã làm mượt (dùng để so ngưỡng và hiển thị)
float gasSlow = 0;                                    // Trung bình chậm của gas (dùng để nhận biết MQ-2 đã ổn định và lấy mức nền)
int   gasBase = 0;                                    // MỨC NỀN: giá trị gas khi không khí sạch, ghi nhận lúc MQ-2 ổn định
int   gasWarnTh = GAS_DEFAULT_WARN;                   // Ngưỡng cảnh báo theo app (V9)
unsigned long lastWarnSeen = 0, lastDangerSeen = 0;   // Lần cuối thấy mức cảnh báo / nguy hiểm
bool  gasArmed = false;                               // true = MQ-2 đã nóng xong, ổn định và được phép báo gas
bool  settleTracking = false;                         // true = đang đếm thời gian gas đứng giá trị
unsigned long settleSince = 0;                        // Thời điểm gas bắt đầu đứng giá trị
unsigned long stateSince = 0;                         // Thời điểm vào trạng thái hiện tại
float tempC = 0, humi = 0;                            // Nhiệt độ và độ ẩm mới nhất
bool  dhtOk = false;                                  // true = DHT22 đang đọc tốt

bool gasWarn = false, gasDanger = false, tempHigh = false;   // Cờ gas cảnh báo, gas nguy hiểm, nhiệt cao
bool fireActive = false;                              // true = đang có cháy (đã xác nhận)
unsigned long flameSince = 0, lastFlameSeen = 0;      // Mốc thời gian thấy lửa

bool autoMode = true;                                 // true = Auto, false = Manual (theo V8)
bool mPump = false, mFan = false, mBuzzer = false, mDoor = false;   // Lệnh tay từ app (V4-V7)

bool outPump = false, outFan = false, outDoor = false, outBuzzer = false;   // Trạng thái đang xuất ra bơm, quạt, cửa, còi
bool pumpRunning = false;                             // Bơm đang chạy liên tục (để tính giới hạn thời gian)
unsigned long pumpStart = 0;                          // Thời điểm bơm bắt đầu chạy

unsigned long tGas = 0, tFlame = 0, tDht = 0, tLcd = 0, tBlynk = 0, tSerial = 0;   // Mốc thời gian các tác vụ định kỳ
unsigned long startMs = 0;                            // Thời điểm khởi động xong (tính thời gian làm nóng MQ-2)

int  prevGasLevel = 0;                                // Mức gas ở vòng trước: 0 không, 1 cảnh báo, 2 nguy hiểm
bool prevFire = false;                                // Trạng thái cháy ở vòng trước
int  pendingGas = 0;                                  // Thông báo gas đang chờ gửi (0 = không, 1/2 = mức gas)
bool pendingFire = false;                             // true = có thông báo cháy đang chờ gửi
unsigned long gasEventMs = 0, fireEventMs = 0;        // Giờ xảy ra báo động đang chờ
unsigned long lastGasEvt[3] = {0, 0, 0};              // Lần cuối ghi nhận thông báo gas theo mức (dùng chỉ số 1 và 2)
bool hasGasEvt[3] = {false, false, false};            // Đã từng ghi nhận thông báo gas ở mức đó chưa
unsigned long lastFireEvt = 0;                        // Lần cuối ghi nhận thông báo cháy
bool hasFireEvt = false;                              // Đã từng ghi nhận thông báo cháy chưa

bool lastFireSent = false;                            // Trạng thái lửa đã gửi lên V3 gần nhất

int warnThreshold() {                                 // Ngưỡng cảnh báo thực tế
  int w = (gasWarnTh <= 0) ? gasBase + GAS_AUTO_MARGIN            // V9 = 0: tự động theo mức nền
                           : max(gasWarnTh, gasBase + GAS_MIN_MARGIN);   // V9 > 0: đúng số bạn kéo, nhưng không thấp hơn nền + 150
  return min(w, 3900);                                // Tối đa 3900 để gas bão hòa luôn bị phát hiện
}

int dangerThreshold() {                               // Ngưỡng nguy hiểm thực tế
  return min(warnThreshold() + GAS_DANGER_GAP, 4000); // Cảnh báo + 800, tối đa 4000
}

int warnHyst() {                                      // Độ trễ khi hạ khỏi cảnh báo
  int margin = warnThreshold() - gasBase;             // Ngưỡng cảnh báo đang cao hơn mức nền bao nhiêu
  return min(GAS_HYST, max(margin / 2, 30));          // Tối đa 250 nhưng không quá nửa khoảng cách tới mức nền (để không bị kẹt ở cảnh báo)
}

// ===================== HÀM GHI NGÕ RA =====================
inline void relayWrite(int pin, bool on) { digitalWrite(pin, RELAY_ACTIVE_LOW ? !on : on); }   // Bật/tắt relay theo mức kích
inline void buzzerWrite(bool on)         { digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_LOW ? !on : on); }   // Bật/tắt còi theo mức kích
inline void ledWrite(bool on)            { digitalWrite(PIN_LED, LED_ACTIVE_LOW ? !on : on); }   // Bật/tắt LED theo mức kích

// Nhịp lặp: sáng onMs trong mỗi chu kỳ periodMs
inline bool pattern(unsigned long now, unsigned long onMs, unsigned long periodMs) {
  return (now % periodMs) < onMs;                     // Trong phần đầu của mỗi chu kỳ thì "sáng"
}

inline bool doubleBeepPattern(unsigned long now) {
  unsigned long phase = now % GAS_BEEP_PERIOD_MS;
  return phase < BEEP_ON_MS ||
         (phase >= BEEP_ON_MS + GAS_BEEP_GAP_MS && phase < 2 * BEEP_ON_MS + GAS_BEEP_GAP_MS);
}

// ===================== NHẬN LỆNH TỪ BLYNK =====================
BLYNK_CONNECTED() {                                   // Chạy mỗi khi vừa kết nối được Blynk cloud
  Blynk.syncVirtual(V8, V9);                          // Lấy giá trị Che_do (V8) và Nguong_gas (V9) từ server để khớp với app
}

BLYNK_WRITE(V4) { mPump   = (param.asInt() == 1); }   // Nút Bom: lưu lệnh bơm
BLYNK_WRITE(V5) { mFan    = (param.asInt() == 1); }   // Nút Quat: lưu lệnh quạt
BLYNK_WRITE(V6) { mBuzzer = (param.asInt() == 1); }   // Nút Coi: lưu lệnh còi
BLYNK_WRITE(V7) { mDoor   = (param.asInt() == 1); }   // Nút Cua: lưu lệnh cửa

BLYNK_WRITE(V8) {                                     // Công tắc Che_do: 0 = Auto, 1 = Manual
  bool newAuto = (param.asInt() == 0);                // true nếu người dùng chọn Auto
  if (newAuto != autoMode) {                          // Chỉ xử lý khi chế độ thật sự đổi
    autoMode = newAuto;                               // Cập nhật chế độ
    mPump = mFan = mBuzzer = mDoor = false;           // Mỗi lần đổi chế độ, đưa mọi lệnh tay về TẮT cho an toàn
    Blynk.virtualWrite(V4, 0);                        // Gạt nút Bom trên app về 0 cho khớp
    Blynk.virtualWrite(V5, 0);                        // Gạt nút Quat về 0
    Blynk.virtualWrite(V6, 0);                        // Gạt nút Coi về 0
    Blynk.virtualWrite(V7, 0);                        // Gạt nút Cua về 0
  }
}

BLYNK_WRITE(V9) {                                     // Thanh trượt Nguong_gas: 0 = tự động, khác 0 = ngưỡng cảnh báo gas
  gasWarnTh = constrain(param.asInt(), 0, 4095);      // Ngưỡng cảnh báo mới (0 = tự động theo mức nền)
}

// ===================== CẢM BIẾN =====================
int readGas() {                                       // Đọc MQ-2: trung bình 16 lần cho đỡ nhiễu
  long sum = 0;                                       // Biến cộng dồn
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_MQ2);   // Đọc 16 lần rồi cộng dồn
  return sum / 16;                                    // Trả về giá trị trung bình
}

void readDhtNow() {                                  // Đọc DHT22 một lần và cập nhật nhiệt độ, độ ẩm
  float t = dht.readTemperature();                    // Đọc nhiệt độ (°C)
  float h = dht.readHumidity();                       // Đọc độ ẩm (%)
  if (!isnan(t) && !isnan(h)) {                       // Cả hai đọc được
    tempC = t; humi = h; dhtOk = true;                // Lưu giá trị, đánh dấu cảm biến tốt
    if (tempC >= TEMP_HIGH_C) tempHigh = true;                  // Đạt ngưỡng → nhiệt cao
    else if (tempC < TEMP_HIGH_C - TEMP_HYST) tempHigh = false; // Xuống dưới ngưỡng - độ trễ → hết nhiệt cao
  } else {                                            // Đọc lỗi
    dhtOk = false;                                    // Đánh dấu cảm biến lỗi
  }
}

void updateSensors(unsigned long now) {
  if (now - tGas >= 200) {                            // Cứ 200 ms đọc gas một lần
    tGas = now;                                       // Ghi lại thời điểm đọc
    gasRaw = readGas();                               // Đọc giá trị gas (trung bình 16 mẫu)
    gasFilt += (gasRaw - gasFilt) * GAS_FILTER_ALPHA; // Làm mượt nhanh: trộn 25% giá trị mới vào giá trị cũ để bớt nhảy loạn
    gasSlow += (gasFilt - gasSlow) * GAS_SLOW_ALPHA;  // Trung bình chậm (khoảng 10 giây)
    int g = (int)gasFilt;                             // Giá trị đã làm mượt dùng để so ngưỡng

    if (!gasArmed) {                                  // MQ-2 chưa ổn định (đang nóng lên: giá trị cao rồi hạ dần)
      gasWarn = gasDanger = false;                    // Chưa báo gas
      bool flat = fabsf(gasFilt - gasSlow) < GAS_FLAT_BAND && g < 3000;   // Đã đứng giá trị (không còn trôi) và không bị bão hòa
      if (!flat) settleTracking = false;              // Còn đang trôi: đếm lại từ đầu
      else if (!settleTracking) { settleTracking = true; settleSince = now; }   // Vừa đứng giá trị: bắt đầu đếm
      bool settled = settleTracking && (now - settleSince >= MQ2_SETTLE_MS) && (now - startMs >= MQ2_WARMUP_MS);   // Đứng giá trị đủ lâu VÀ đã qua thời gian làm nóng tối thiểu
      if (settled || (now - startMs) >= MQ2_MAX_WARMUP_MS) {   // Ổn định xong, hoặc quá 3 phút
        gasBase = min((int)gasSlow, BASELINE_CAP);    // Ghi nhận mức nền (giới hạn tối đa để MQ-2 kẹt cao vẫn bị coi là bất thường)
        gasArmed = true;                              // Bắt đầu phát hiện gas
      }
    } else {                                          // MQ-2 đã sẵn sàng
      int warnTh = warnThreshold();                   // Ngưỡng cảnh báo thực tế
      int dangerTh = dangerThreshold();               // Ngưỡng nguy hiểm thực tế
      if (g >= warnTh) { gasWarn = true; lastWarnSeen = now; }               // Vượt ngưỡng cảnh báo → bật cờ
      else if (gasWarn && g < warnTh - warnHyst() && now - lastWarnSeen >= GAS_HOLD_MS) gasWarn = false;   // Hạ đủ thấp và đã giữ đủ lâu → tắt cờ
      if (g >= dangerTh) { gasDanger = true; lastDangerSeen = now; }         // Vượt ngưỡng nguy hiểm → bật cờ
      else if (gasDanger && g < dangerTh - GAS_DANGER_HYST && now - lastDangerSeen >= GAS_HOLD_MS) gasDanger = false;   // Hạ đủ thấp và đã giữ đủ lâu → tắt cờ
    }
  }

  if (now - tFlame >= 50) {                           // Cứ 50 ms đọc cảm biến lửa một lần
    tFlame = now;                                     // Ghi lại thời điểm đọc
    bool flameNow = (digitalRead(PIN_FLAME) == (FLAME_ACTIVE_LOW ? LOW : HIGH));   // true = cảm biến đang thấy lửa
    if (flameNow) {                                   // Đang thấy lửa
      if (flameSince == 0) flameSince = now;          // Lần đầu thấy: ghi lại mốc bắt đầu
      lastFlameSeen = now;                            // Ghi lại lần cuối thấy lửa
      if (now - flameSince >= FLAME_CONFIRM_MS) fireActive = true;   // Thấy đủ lâu → xác nhận có cháy
    } else {                                          // Không thấy lửa
      if (now - lastFlameSeen > FLAME_GAP_MS) flameSince = 0;        // Mất tín hiệu quá khoảng cho phép → đếm lại từ đầu
      if (fireActive && now - lastFlameSeen >= FIRE_CLEAR_MS) fireActive = false;   // Hết lửa đủ lâu → tắt báo cháy
    }
  }

  if (now - tDht >= 2000) {                           // Cứ 2 giây đọc DHT22 một lần
    tDht = now;                                       // Ghi lại thời điểm đọc
    readDhtNow();                                     // Đọc nhiệt độ và độ ẩm
  }
}

void evaluateState() {                                // Xác định trạng thái theo thứ tự ưu tiên
  State next;                                         // Trạng thái mới
  if (fireActive)                 next = ST_FIRE;     // Có cháy: ưu tiên cao nhất
  else if (gasDanger)             next = ST_GAS;      // Gas nguy hiểm
  else if (gasWarn || tempHigh)   next = ST_WARN;     // Gas cảnh báo hoặc nhiệt độ cao
  else                            next = ST_NORMAL;   // Bình thường
  if (next != state) { state = next; stateSince = millis(); }   // Đổi trạng thái thì ghi lại thời điểm (để giới hạn thời gian kêu còi ở mức cảnh báo)
}

// Chế độ Manual chỉ có hiệu lực khi: đã chọn Manual, đang online, và hệ thống đang bình thường/cảnh báo.
// Gas nguy hiểm hoặc cháy luôn do tự động xử lý (an toàn); mất kết nối thì tự về Auto.
bool manualHonored() {
  return (!autoMode) && Blynk.connected() && (state == ST_NORMAL || state == ST_WARN);   // Đủ cả 3 điều kiện mới cho tay điều khiển
}

// ===================== NGÕ RA =====================
void applyOutputs(unsigned long now) {
  bool wantFan = false, wantPump = false, wantDoor = false;   // Trạng thái mong muốn của quạt, bơm, cửa
  bool manual = manualHonored();                      // Tính 1 lần: có đang cho điều khiển tay không

  if (manual) {                                       // Chế độ Manual: làm theo nút trên app
    wantFan = mFan; wantPump = mPump; wantDoor = mDoor;   // Quạt, bơm, cửa theo V5, V4, V7
  } else {                                            // Chế độ Auto: tự điều khiển theo trạng thái
    switch (state) {                                  // Chọn theo trạng thái
      case ST_NORMAL: break;                          // Bình thường: tắt hết
      case ST_WARN:   wantFan = true; break;          // Cảnh báo: bật quạt
      case ST_GAS:    wantFan = true; wantDoor = true; break;   // Gas nguy hiểm: quạt + mở cửa
      case ST_FIRE:   wantPump = true; wantDoor = true; wantFan = FAN_ON_FIRE; break;   // Cháy: bơm + mở cửa (+ quạt)
    }
  }

  if (wantPump) {                                     // Bảo vệ bơm: giới hạn thời gian chạy liên tục
    if (!pumpRunning) { pumpRunning = true; pumpStart = now; }   // Vừa bắt đầu chạy: ghi mốc thời gian
    if (now - pumpStart > PUMP_MAX_MS) wantPump = false;         // Chạy quá 60 giây thì cắt
  } else {                                            // Không cần bơm
    pumpRunning = false;                              // Reset trạng thái chạy liên tục
  }

  if (wantPump != outPump) { outPump = wantPump; relayWrite(PIN_PUMP, outPump); }   // Chỉ ghi relay bơm khi có thay đổi
  if (wantFan  != outFan)  { outFan  = wantFan;  relayWrite(PIN_FAN,  outFan); }    // Chỉ ghi relay quạt khi có thay đổi
  if (wantDoor != outDoor) {                          // Chỉ xử lý cửa khi có thay đổi
    outDoor = wantDoor;                               // Cập nhật trạng thái cửa
    if (DOOR_ENABLED) doorServo.write(outDoor ? DOOR_OPEN_ANGLE : DOOR_CLOSED_ANGLE);   // Quay servo (nếu đã bật servo)
  }

  // Còi luôn phản ánh cảnh báo đang hiển thị trên LCD.
  bool led = false, buz = false;
  switch (state) {
    case ST_NORMAL:
      break;
    case ST_WARN:
      led = pattern(now, 500, 1500);
      buz = gasWarn ? doubleBeepPattern(now) : pattern(now, BEEP_ON_MS, TEMP_BEEP_PERIOD_MS);
      break;
    case ST_GAS:
      led = pattern(now, 150, 300);
      buz = true;
      break;
    case ST_FIRE:
      led = true;
      buz = true;
      break;
  }
  if (manual && state == ST_NORMAL) buz = mBuzzer;
  outBuzzer = buz;                                    // Ghi nhớ trạng thái còi để in Serial
  ledWrite(led);                                      // Xuất ra LED
  buzzerWrite(buz);                                   // Xuất ra còi
}

// ===================== LCD =====================
// Thông báo dòng 2 theo trạng thái (không dấu vì LCD1602 không có chữ tiếng Việt có dấu)
const char* lcdMessage() {
  switch (state) {                                    // Chọn câu theo trạng thái
    case ST_FIRE: return "Chay! Chay! Kich hoat che do bao ve";   // Có cháy
    case ST_GAS:  return "Phat hien khi gas nguy hiem";           // Gas ở ngưỡng nguy hiểm
    case ST_WARN: return gasWarn ? "Phat hien co khi gas" : "CANH BAO! NHIET DO NHA TANG CAO";   // Gas cảnh báo (hoặc nhiệt độ nhà tăng cao nếu không phải do gas); câu dài nên chạy chữ
    default:      return "HT binh thuong";            // Bình thường
  }
}

char lcdLastBottom[17] = "";                          // Nội dung dòng 2 đã vẽ lần trước (xóa chuỗi này để buộc vẽ lại)

// Vẽ dòng 2: câu ngắn (<= 16 ký tự) đứng yên, câu dài thì chạy chữ (cuộn từ phải sang trái)
void drawBottomLine(const char* msg, unsigned long now) {
  static char lastMsg[48] = "";                       // Câu đang hiển thị (để biết khi nào đổi câu)
    static unsigned long lastStep = 0;                  // Thời điểm lần cuộn gần nhất
  static size_t offset = 0;                           // Vị trí bắt đầu của cửa sổ 16 ký tự trên câu

  if (strcmp(msg, lastMsg) != 0) {                    // Câu mới khác câu cũ
    strncpy(lastMsg, msg, sizeof(lastMsg) - 1);       // Nhớ câu mới
    lastMsg[sizeof(lastMsg) - 1] = '\0';              // Đảm bảo kết thúc chuỗi
    offset = 0;                                       // Bắt đầu cuộn lại từ đầu câu
    lastStep = now;                                   // Reset bộ đếm cuộn
  }

  char line[17];                                      // Nội dung 16 ký tự sẽ hiển thị
  size_t len = strlen(msg);                           // Độ dài câu
  if (len <= 16) {                                    // Câu vừa 1 dòng
    snprintf(line, sizeof(line), "%-16s", msg);       // Căn trái, đệm khoảng trắng cho đủ 16 ký tự
    if (LCD_WARMUP_DOT && !gasArmed && len < 16 && (now / 500) % 2 == 0) line[15] = '.';   // MQ-2 chưa ổn định: nháy 1 dấu chấm ở góc phải (báo hiệu chưa báo gas)
  } else {                                            // Câu dài: chạy chữ
    if (now - lastStep >= 300) { lastStep = now; offset++; }   // Cứ 300 ms cuộn 1 ký tự
    size_t cycle = len + 4;                           // Một vòng cuộn = câu + 4 khoảng trắng nối đuôi
    offset %= cycle;                                  // Hết vòng thì quay lại đầu
    for (size_t i = 0; i < 16; i++) {                 // Lấy 16 ký tự liên tiếp bắt đầu từ vị trí offset
      size_t k = (offset + i) % cycle;                // Vị trí ký tự (vòng tròn)
      line[i] = (k < len) ? msg[k] : ' ';             // Ký tự của câu, hoặc khoảng trắng ở phần nối đuôi
    }
    line[16] = '\0';                                  // Kết thúc chuỗi
  }

  if (strcmp(line, lcdLastBottom) != 0) {             // Chỉ ghi ra LCD khi nội dung đổi (giảm nhấp nháy, giảm tải I2C)
    lcd->setCursor(0, 1);                             // Con trỏ về đầu dòng 2
    lcd->print(line);                                 // In dòng 2
    strcpy(lcdLastBottom, line);                      // Nhớ lại nội dung đã vẽ
  }
}

void updateLcd(unsigned long now) {
  if (!lcd) return;                                   // Không có LCD thì bỏ qua

  static char lastTop[32] = "";                       // Nội dung dòng 1 đã vẽ lần trước
  static unsigned long lastRefresh = 0;               // Lần vẽ lại toàn bộ gần nhất
  if (now - lastRefresh >= 5000) {                    // Cứ 5 giây vẽ lại toàn bộ (xóa ký tự rác do nhiễu từ bơm/relay)
    lastRefresh = now;                                // Ghi lại thời điểm
    lastTop[0] = '\0';                                // Buộc vẽ lại dòng 1
    lcdLastBottom[0] = '\0';                          // Buộc vẽ lại dòng 2
  }

  char top[32];                                       // Dòng 1: nhiệt độ, độ ẩm, mức gas
  int g = (int)gasFilt;                               // Mức gas (ADC đã làm mượt) để hiển thị
  if (g < 0) g = 0;                                   // Không cho âm
  if (g > 9999) g = 9999;                             // Giới hạn 4 chữ số cho vừa 16 cột
  if (dhtOk) snprintf(top, sizeof(top), "T:%2d H:%2d G:%4d", constrain((int)tempC, 0, 99), constrain((int)humi, 0, 99), g);   // Ví dụ: T:29 H:65 G:1150
  else       snprintf(top, sizeof(top), "T:-- H:-- G:%4d", g);   // DHT22 lỗi thì hiện gạch ngang
  if (strcmp(top, lastTop) != 0) {                    // Chỉ ghi khi dòng 1 đổi
    lcd->setCursor(0, 0);                             // Con trỏ về đầu dòng 1
    lcd->print(top);                                  // In dòng 1
    strcpy(lastTop, top);                             // Nhớ lại nội dung đã vẽ
  }

  drawBottomLine(lcdMessage(), now);               // Vẽ dòng 2 theo trạng thái (đứng yên hoặc chạy chữ)
}

// ===================== BLYNK: GỬI DỮ LIỆU, THÔNG BÁO, GIỮ KẾT NỐI =====================
void pushBlynk() {                                    // Gửi dữ liệu cảm biến lên app (gọi mỗi 2 giây)
  if (!Blynk.connected()) return;                     // Chưa online thì không gửi
  Blynk.virtualWrite(V0, (int)gasFilt);               // V0 GAS: giá trị ADC MQ-2 (đã làm mượt)
  if (dhtOk) {                                        // Chỉ gửi khi DHT22 đọc tốt
    Blynk.virtualWrite(V1, tempC);                    // V1 Nhiet_do (°C)
    Blynk.virtualWrite(V2, humi);                     // V2 Do_am (%)
  }
  Blynk.virtualWrite(V3, fireActive ? 1 : 0);         // V3 Lua: 1 = đang cháy
  lastFireSent = fireActive;                          // Ghi nhớ đã gửi trạng thái lửa nào
}

void pushFireIfChanged() {                            // Gửi trạng thái lửa NGAY khi vừa đổi (khỏi chờ 2 giây)
  if (!Blynk.connected()) return;                     // Chưa online thì thôi
  if (fireActive != lastFireSent) {                   // Khác với lần đã gửi
    Blynk.virtualWrite(V3, fireActive ? 1 : 0);       // Gửi ngay lên app
    lastFireSent = fireActive;                        // Ghi nhớ
  }
}

// Gửi thông báo đẩy ĐÚNG 1 LẦN mỗi khi vừa chuyển sang báo động (hoặc leo thang gas cảnh báo → nguy hiểm)
void sendAlerts(unsigned long now) {
  int gl = gasDanger ? 2 : (gasWarn ? 1 : 0);         // Mức gas hiện tại: 0 không, 1 cảnh báo, 2 nguy hiểm
  if (gl > prevGasLevel && (!hasGasEvt[gl] || now - lastGasEvt[gl] >= GAS_EVENT_COOLDOWN_MS)) {   // Mức gas vừa tăng lên VÀ đã quá thời gian chờ của mức đó
    pendingGas = gl; gasEventMs = now;                // Cần gửi thông báo
    hasGasEvt[gl] = true; lastGasEvt[gl] = now;       // Ghi nhận thời điểm để tính thời gian chờ lần sau
  }
  prevGasLevel = gl;                                  // Nhớ mức gas cho vòng sau
  if (fireActive && !prevFire && (!hasFireEvt || now - lastFireEvt >= FIRE_EVENT_COOLDOWN_MS)) {   // Vừa chuyển sang cháy VÀ đã quá thời gian chờ
    pendingFire = true; fireEventMs = now;            // Cần gửi thông báo
    hasFireEvt = true; lastFireEvt = now;             // Ghi nhận thời điểm để tính thời gian chờ lần sau
  }
  prevFire = fireActive;                              // Nhớ trạng thái cháy cho vòng sau

  if (!Blynk.connected()) return;                     // Đang offline thì giữ cờ chờ, khi online lại sẽ xét gửi bù
  if (pendingFire) {                                  // Có thông báo cháy đang chờ
    pendingFire = false;                              // Xóa cờ (dù gửi hay bỏ thì cũng không xét lại)
    if (now - fireEventMs <= EVENT_MAX_AGE_MS)        // Còn "mới" (chưa quá 5 phút) thì mới gửi
      Blynk.logEvent("fire_alert", "Phat hien chay!");   // Gửi Event fire_alert (Critical)
  }
  if (pendingGas) {                                   // Có thông báo gas đang chờ
    int lv = pendingGas;                              // Mức gas cần báo
    pendingGas = 0;                                   // Xóa cờ
    if (now - gasEventMs <= EVENT_MAX_AGE_MS)         // Còn "mới" thì mới gửi
      Blynk.logEvent("gas_alert", lv >= 2 ? "Phat hien khi gas nguy hiem!" : "Phat hien khi gas!");   // Gửi Event gas_alert (Warning)
  }
}

void maintainBlynk(unsigned long now) {               // Giữ kết nối Blynk mà không làm đứng logic báo cháy
  static unsigned long lastTry = 0;                   // Thời điểm lần thử nối cloud gần nhất
  static bool tried = false;                          // Đã từng thử chưa (lần đầu thử ngay khi có WiFi)
  if (WiFi.status() != WL_CONNECTED) return;          // Chưa có WiFi thì chưa nối cloud (ESP32 tự nối lại WiFi)
  if (Blynk.connected()) { Blynk.run(); return; }     // Đang online: xử lý dữ liệu Blynk (nhận lệnh, giữ kết nối)
  if (tried && now - lastTry < BLYNK_RETRY_MS) return;   // Chưa đủ 15 giây kể từ lần thử trước thì chờ
  tried = true;                                       // Đánh dấu đã thử
  lastTry = now;                                      // Ghi lại thời điểm thử
  Blynk.connect(BLYNK_TRY_MS);                        // Thử nối cloud, chờ tối đa 1.5 giây
}

uint8_t findLcdAddr() {                               // Dò địa chỉ I2C của LCD
  const uint8_t cand[] = {0x27, 0x3F};                // Hai địa chỉ thường gặp
  for (uint8_t a : cand) {                            // Thử lần lượt
    Wire.beginTransmission(a);                        // Gửi thử tới địa chỉ này
    if (Wire.endTransmission() == 0) return a;        // Có thiết bị trả lời → dùng địa chỉ này
  }
  return 0x27;                                        // Không thấy thì dùng 0x27
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);                               // Mở Serial 115200
  Serial.println("PCCC gas_fire_guard + Blynk");      // In tên chương trình mỗi lần khởi động

  pinMode(PIN_PUMP, OUTPUT);   relayWrite(PIN_PUMP, false);    // Bơm: ngõ ra, đưa về TẮT trước tiên
  pinMode(PIN_FAN, OUTPUT);    relayWrite(PIN_FAN, false);     // Quạt: ngõ ra, TẮT
  pinMode(PIN_BUZZER, OUTPUT); buzzerWrite(false);             // Còi: ngõ ra, IM
  pinMode(PIN_LED, OUTPUT);    ledWrite(false);                // LED: ngõ ra, TẮT
  pinMode(PIN_FLAME, INPUT);                                   // Cảm biến lửa: ngõ vào

  analogReadResolution(12);                           // ADC 12 bit (0-4095)
  analogSetPinAttenuation(PIN_MQ2, ADC_11db);         // Dải đo rộng nhất cho chân MQ-2
  gasFilt = readGas();                                // Đọc gas lần đầu làm mốc cho bộ lọc làm mượt
  gasSlow = gasFilt;                                  // Trung bình chậm cũng bắt đầu từ giá trị này

  if (DOOR_ENABLED) {                                 // Chỉ khởi tạo servo khi đã bật servo
    ESP32PWM::allocateTimer(0);                       // Dành timer PWM số 0 cho servo
    doorServo.setPeriodHertz(50);                     // Xung 50 Hz cho servo SG90
    doorServo.attach(PIN_SERVO, 500, 2400);           // Gắn servo vào chân PIN_SERVO
    doorServo.write(DOOR_CLOSED_ANGLE);               // Đưa cửa về vị trí đóng
  }

  dht.begin();                                        // Khởi động DHT22

  Wire.begin(PIN_SDA, PIN_SCL);                       // Khởi động I2C trên chân SDA/SCL
  lcd = new LiquidCrystal_I2C(findLcdAddr(), 16, 2);  // Tạo LCD với địa chỉ dò được
  lcd->init();                                        // Khởi tạo LCD
  lcd->backlight();                                   // Bật đèn nền

  buzzerWrite(true); delay(300); buzzerWrite(false);  // Tự thử còi: kêu 0.3 giây rồi im (nếu kêu mãi thì đảo BUZZER_ACTIVE_LOW)

  WiFi.mode(WIFI_STA);                                // ESP32 làm thiết bị khách của WiFi
  WiFi.setAutoReconnect(true);                        // Tự nối lại WiFi khi bị rớt
  WiFi.begin(WIFI_SSID, WIFI_PASS);                   // Bắt đầu nối WiFi (không chờ: logic báo cháy chạy ngay)
  Blynk.config(BLYNK_AUTH_TOKEN);                     // Khai báo token (việc nối cloud do maintainBlynk() lo)

  delay(1000);                                        // DHT22 cần khoảng 1 giây sau khi cấp điện mới đọc được
  readDhtNow();                                       // Đọc nhiệt độ/độ ẩm ngay để LCD có số liệu từ đầu
  tDht = millis();                                    // Lần đọc định kỳ kế tiếp sẽ tính từ bây giờ
  startMs = millis();                                 // Ghi lại mốc bắt đầu để tính thời gian làm nóng MQ-2
  updateLcd(millis());                                // Vẽ màn hình ngay: T/H/G ở dòng 1, "HT binh thuong" ở dòng 2
}

// ===================== LOOP =====================
void loop() {
  unsigned long now = millis();                       // Thời gian đã chạy từ lúc khởi động (ms)

  maintainBlynk(now);                                 // Giữ kết nối Blynk (không chặn lâu)

  updateSensors(now);                                 // Đọc cảm biến
  evaluateState();                                    // Xác định trạng thái
  applyOutputs(now);                                  // Điều khiển bơm, quạt, cửa, LED, còi
  sendAlerts(now);                                    // Gửi thông báo Blynk nếu vừa chuyển sang báo động
  pushFireIfChanged();                                // Cập nhật V3 ngay khi trạng thái lửa đổi

  if (now - tLcd >= 100)           { tLcd = now;    updateLcd(now); }   // Cứ 100 ms cập nhật LCD (đủ mượt cho chữ chạy)
  if (now - tBlynk >= BLYNK_PUSH_MS) { tBlynk = now; pushBlynk(); }     // Cứ 2 giây gửi dữ liệu lên Blynk

  if (now - tSerial >= 1000) {                        // Cứ 1 giây in trạng thái ra Serial
    tSerial = now;                                    // Ghi lại thời điểm in
    Serial.printf("gas=%d raw=%d base=%d warn=%d danger=%d v9=%d armed=%d T=%.1f H=%.0f flame=%d do=%d state=%d mode=%s fan=%d pump=%d buzzer=%d door=%d wifi=%d blynk=%d\n",   // Mẫu dòng in
                  (int)gasFilt, gasRaw, gasBase, warnThreshold(), dangerThreshold(), gasWarnTh, gasArmed ? 1 : 0, tempC, humi, fireActive, digitalRead(PIN_FLAME), state,   // Gas mượt, gas thô, mức nền, 2 ngưỡng thực tế, V9 từ app, MQ-2 sẵn sàng, nhiệt độ, độ ẩm, lửa, DO thô, trạng thái
                  manualHonored() ? "MAN" : "AUTO", outFan, outPump, outBuzzer, outDoor,                          // Chế độ, quạt, bơm, còi, cửa
                  WiFi.status() == WL_CONNECTED, Blynk.connected());                                              // WiFi và Blynk đã nối chưa
  }
}
