/*
 * =====================================================================
 * DỰ ÁN: VÒNG ĐEO CỔ THÔNG MINH - SMART POSTURER
 * =====================================================================
 * 
 * MÔ TẢ DỰ ÁN:
 * Thiết bị vòng đeo cổ thông minh giúp cảnh báo và nhắc nhở người dùng
 * về tư thế ngồi làm việc, giúp bảo vệ sức khỏe cổ và cột sống.
 * 
 * TÍNH NĂNG CHÍNH:
 * 
 * 1. CẢNH BÁO CÚI NGƯỜI
 *    - Phát hiện góc nghiêng của đầu vượt quá ngưỡng an toàn (>25 độ)
 *    - Cảnh báo bằng rung và đèn LED khi phát hiện tư thế không đúng
 * 
 * 2. CẢNH BÁO NGHIÊNG/XOAY CỔ
 *    - Phát hiện khi người dùng nghiêng đầu sang trái/phải quá lâu
*    - Cảnh báo bằng rung và đèn LED khi phát hiện tư thế không đúng
 * 
 * 3. NHẮC NHỞ THỜI GIAN NGHỈ
 *    - Sau 30-45 phút ngồi liên tục, thiết bị sẽ rung nhẹ
 * 
 * LINH KIỆN:
 * - ESP32: 
 * - MPU9250: 
 * - LED RGB: 
 * - Buzzer: Cảnh báo âm thanh
 * - Motor rung: 
 * 
 * =====================================================================
 */

#include <MPU9250_asukiaaa.h>
#include <SimpleKalmanFilter.h>
#include <Tone32.h>

#define RED1 18
#define RED2 5
#define GREEN 4
#define BUZZER 19
#define MOTOR 23

MPU9250_asukiaaa mySensor;
SimpleKalmanFilter gX_kalman(5, 5, 0.005);          
SimpleKalmanFilter gY_kalman(5, 5, 0.005);          
SimpleKalmanFilter gZ_kalman(5, 5, 0.005);          
                                                 
                                                    
SimpleKalmanFilter aY_kalman(0.01, 0.01, 0.005);
SimpleKalmanFilter aZ_kalman(0.01, 0.01, 0.005);

// SimpleKalmanFilter mX_kalman(1, 1, 0.005);
// SimpleKalmanFilter mY_kalman(1, 1, 0.005);
// SimpleKalmanFilter mZ_kalman(1, 1, 0.005);

// Ngưỡng cảnh báo tư thế
const float NECK_TILT_THRESHOLD = 25.0;           // Góc cúi người tối đa (độ)
const float NECK_SIDE_THRESHOLD = 20.0;           // Góc nghiêng sang trái/phải tối đa (độ)
const float NECK_ROTATION_THRESHOLD = 30.0;       // Góc xoay cổ tối đa (độ)
const unsigned long BAD_POSTURE_TIME = 5000;      // Thời gian tư thế xấu trước khi cảnh báo (ms)
const unsigned long REST_REMINDER_TIME = 30 * 60 * 1000; // Nhắc nghỉ sau 30 phút (ms)

// Biến trạng thái
unsigned long badPostureStartTime = 0;
unsigned long lastRestReminderTime = 0;
bool inBadPosture = false;
bool isGoodPosture = true;

// Hàm tính góc pitch (góc cúi/ngửa) từ gia tốc kế
float calculatePitchAngle(float aX, float aY, float aZ) {
  // Tính góc pitch từ dữ liệu accelerometer
  //Đảo dấu aZ vì cảm biến đặt trên lưng (mặt hướng lên)
  float pitch = atan2(aX, sqrt(aY*aY + aZ*aZ)) * 180/PI;
  // float pitch = atan2(aX, sqrt(aY*aY + aZ*aZ)) * 180.0 / PI;
  return pitch;  // Đảo dấu để phù hợp với hướng đặt cảm biến
}

// Hàm tính góc roll (góc nghiêng trái/phải) từ gia tốc kế
float calculateRollAngle(float aY, float aZ) {
  // Tính góc roll từ dữ liệu accelerometer
 // Đảo dấu aZ vì cảm biến đặt trên lưng (mặt hướng lên)
  float roll = atan2(aY, -aZ) * 180/PI;
  // float roll = atan2(aY, -aZ) * 180.0 / PI;
  return roll;
}

// Hàm kiểm tra tư thế cúi người
bool checkForwardBend(float pitchAngle) {
  // Kiểm tra nếu góc pitch vượt ngưỡng
  return (abs(pitchAngle) > NECK_TILT_THRESHOLD);
}

// Hàm kiểm tra nghiêng cổ sang trái/phải
bool checkSideTilt(float rollAngle) {
  // Kiểm tra nếu góc roll vượt ngưỡng
  return (abs(rollAngle+90) > NECK_SIDE_THRESHOLD);
}

// Hàm kiểm tra xoay cổ dựa trên gyroscope
bool checkNeckRotation(float gX, float gY, float gZ) {
  // Kiểm tra tốc độ góc quay vượt ngưỡng
  return (abs(gX) > NECK_ROTATION_THRESHOLD || 
          abs(gY) > NECK_ROTATION_THRESHOLD || 
          abs(gZ) > NECK_ROTATION_THRESHOLD);
}

// Hàm phát âm thanh cảnh báo bằng buzzer
void playWarningSound() {
  // Phát âm thanh ngắn (beep) 2 lần
  for (int i = 0; i < 5; i++) {
    digitalWrite(BUZZER, LOW);   // Bật buzzer
    delay(100);                   // Kêu trong 100ms
    digitalWrite(BUZZER, HIGH);    // Tắt buzzer
    delay(100);                   // Nghỉ 100ms
  }
}

// Hàm phát âm thanh nhẹ nhàng cho nhắc nghỉ
void playSoftReminder() {
  // Phát âm thanh nhẹ 1 lần
  digitalWrite(BUZZER, LOW);
  delay(150);                     // Kêu dài hơn, nhẹ nhàng hơn
  digitalWrite(BUZZER, HIGH);
}

// Hàm cảnh báo tư thế (rung + LED đỏ + Buzzer)
void triggerPostureWarning() {
  digitalWrite(GREEN, LOW);
  digitalWrite(RED1, HIGH); 
  digitalWrite(RED2, HIGH);
  
  // Phát âm thanh cảnh báo
  playWarningSound();
  
  // Rung cảnh báo
  for (int i = 0; i < 5; i++) {
  digitalWrite(MOTOR, HIGH);    // Bật motor rung
  delay(300);                   // Rung trong 300ms
  digitalWrite(MOTOR, LOW);     // Tắt motor rung
  delay(300);
  }
}

// Hàm nhắc nhở nghỉ ngơi (rung nhẹ + buzzer nhẹ)
void triggerRestReminder() {
  // Rung nhẹ 3 lần + buzzer nhẹ để nhắc người dùng nghỉ
  for (int j = 0; j < 3; j++) {
    digitalWrite(MOTOR, HIGH);
    playSoftReminder();         // Phát âm thanh nhẹ
    digitalWrite(MOTOR, LOW);
    delay(300);                 // Nghỉ giữa các lần nhắc
  }
}

// Hàm kiểm tra thời gian nghỉ
void checkRestReminder() {
  unsigned long currentTime = millis();
  
  // Kiểm tra nếu đã đủ thời gian cần nhắc nghỉ
  if (currentTime - lastRestReminderTime >= REST_REMINDER_TIME) {
    triggerRestReminder();
    lastRestReminderTime = currentTime;
  }
}

// Hàm reset trạng thái tốt
void setGoodPosture() {
  isGoodPosture = true;
  inBadPosture = false;
  badPostureStartTime = 0;
  digitalWrite(GREEN, HIGH);
  digitalWrite(RED1, LOW);
  digitalWrite(RED2, LOW);
}

// =====================================================================

hw_timer_t * timer = NULL;       
uint64_t timeRead = 0;       

float gX, gY, gZ;            //Gyro X, Y, Z
float aX, aY, aZ;            //Acceleration X, Y, Z
//float mX, mY, mZ;            //Magneto X, Y, Z
char buffer[30];             //output format için string

double cycletime = 0;
double cycletimems = 0;
double cyclestarttime = 0;
double cycleendtime = 0;

void setup() {


  pinMode(RED1, OUTPUT);   //RED
  pinMode(RED2, OUTPUT);   //RED2
  pinMode(GREEN, OUTPUT);  //GREEN
  pinMode(BUZZER, OUTPUT); //BUZZER
  pinMode(MOTOR, OUTPUT);  //MOTOR
  
  // Khởi tạo trạng thái ban đầu
  digitalWrite(GREEN, HIGH);   // LED xanh sáng - trạng thái tốt
  digitalWrite(RED1, LOW);
  digitalWrite(RED2, LOW);
  digitalWrite(BUZZER, HIGH);   // Buzzer tắt
  digitalWrite(MOTOR, LOW);    // Motor tắt
  
  Serial.begin(115200);                             //baud rate   
  Wire.begin();                                      
  mySensor.setWire(&Wire);
  mySensor.beginGyro(GYRO_FULL_SCALE_2000_DPS);    
  mySensor.beginAccel(ACC_FULL_SCALE_16_G);        
  //mySensor.beginMag();                           
  timer = timerBegin(1000);     
  
  // Khởi tạo timer cho nhắc nghỉ
  lastRestReminderTime = millis();
  /*
  mySensor.magXOffset = 2;                         
  mySensor.magZOffset = 63;
  */ 
}

void loop() {
 
  mySensor.gyroUpdate();      
  gX = mySensor.gyroX();
  gY = mySensor.gyroY();
  gZ = mySensor.gyroZ();

  mySensor.accelUpdate();     
  aX = mySensor.accelX();
  aY = mySensor.accelY();
  aZ = mySensor.accelZ();

  // mySensor.magUpdate();        
  // mX = mySensor.magX();
  // mY = mySensor.magY();
  // mZ = mySensor.magZ();


  
  
  gX = gX_kalman.updateEstimate(gX);
  gY = gY_kalman.updateEstimate(gY);
  gZ = gZ_kalman.updateEstimate(gZ);

  aX = aX_kalman.updateEstimate(aX);
  aY = aY_kalman.updateEstimate(aY);
  aZ = aZ_kalman.updateEstimate(aZ);

  // mX = mX_kalman.updateEstimate(mX);
  // mY = mY_kalman.updateEstimate(mY);
  // mZ = mZ_kalman.updateEstimate(mZ);

  /*
  gX = gX - 0.98;           //GYRO OFFSET
  gY = gY + 1.69;
  gZ = gZ + 0.92;


  if (-0.50 < gX && gX < +0.50){
    gX = 0;
  }

  if (-0.50 < gY && gY < +0.50){
    gY = 0;
  }

  if (-0.50 < gZ && gZ < +0.50){
    gZ = 0;
  }

  aY = aY + 0.01;            // ACC OFFSET
  aZ = aZ - 0.02;

  if (-0.01 < aX && aX < +0.01){
    aX = 0;
  }
  
  if (-0.01 < aY && aY < +0.01){
    aY = 0;
  }

  if (-0.01 < aZ && aZ < +0.01){
    aZ = 0;
  }

  */
  

  
  // Tính toán góc nghiêng từ dữ liệu cảm biến
  float pitchAngle = calculatePitchAngle(aX, aY, aZ);  // Góc cúi/ngửa
  float rollAngle = calculateRollAngle(aY, aZ);        // Góc nghiêng trái/phải
  
  // Kiểm tra các tư thế không đúng
  bool isBadPostureNow = false;
  
  // 1. Kiểm tra cúi người
  if (checkForwardBend(pitchAngle)) {
    isBadPostureNow = true;
  }
  
  // 2. Kiểm tra nghiêng cổ sang trái/phải
  if (checkSideTilt(rollAngle)) {
    isBadPostureNow = true;
  }
  
  // 3. Kiểm tra xoay cổ quá mức
  if (checkNeckRotation(gX, gY, gZ)) {
    isBadPostureNow = true;
  }
  
  // Xử lý trạng thái tư thế
  unsigned long currentTime = millis();
  
  if (isBadPostureNow) {
    // Nếu đang ở tư thế xấu
    if (!inBadPosture) {
      // Mới bắt đầu tư thế xấu
      inBadPosture = true;
      badPostureStartTime = currentTime;
    } else {
      // Đã ở tư thế xấu một thời gian
      if (currentTime - badPostureStartTime >= BAD_POSTURE_TIME) {
        // Đã vượt quá thời gian cho phép -> Cảnh báo
        triggerPostureWarning();
        // Reset timer để không cảnh báo liên tục
        badPostureStartTime = currentTime;
      }
    }
  } else {
    // Tư thế tốt
    if (inBadPosture || !isGoodPosture) {
      setGoodPosture();
    }
  }
  
  // 4. Kiểm tra thời gian nghỉ ngơi
  checkRestReminder();
  
  // Debug: In ra góc nghiêng (có thể bỏ comment để xem giá trị)
  
  Serial.print("Pitch: ");
  Serial.print(pitchAngle);
  Serial.print(" | Roll: ");
  Serial.print(rollAngle);
  Serial.print(" | gX: ");
  Serial.print(gX);
  Serial.print(" | gY: ");
  Serial.print(gY);
  Serial.print(" | gZ: ");
  Serial.println(gZ);
  
  