#include <Arduino.h>
#include <Servo.h>

#define PIN_SERVO         PA8

#define STEP_PIN          PA0   
#define DIR_PIN           PA1   
#define EN_PIN            PA4   

const long STEPS_PER_REV      = 3200; 
const int SO_VONG             = 40;   
const long TONG_BUOC          = STEPS_PER_REV * SO_VONG;

const uint32_t TOC_DO_DELAY_US    = 75;   
const uint32_t KHOI_DONG_DELAY_US = 3800; 

const bool DIR_LIFT  = false; 
const bool DIR_LOWER = true;  

const float TARGET_SENSOR2    = 7.0f;  // Ngưỡng kẹp vừa đủ của Cảm biến 2 (Mạch 2)
const float TARGET_SENSOR3    = 9.5f;  // Ngưỡng kẹp vừa đủ của Cảm biến 3 (Mạch 3)
const float MAX_SAFE_FORCE    = 12.0f; // Ngưỡng an toàn tối đa (chống bóp nát vật)

const int SERVO_OPEN_ANGLE    = 0;     // Góc mở ban đầu của servo (độ)
const int SERVO_MAX_CLOSE     = 90;    // Góc đóng tối đa 
const unsigned long TIME_HOLD  = 3000;  // Thời gian giữ vật trên cao (ms)
// Khởi tạo UART2 đọc Cảm biến 3 (PA3: RX, PA2: TX)
HardwareSerial SerialSensor3(PA3, PA2); 

Servo gripperServo;

float forceSensor2 = 0.0f; 
float forceSensor3 = 0.0f; 
int currentServoAngle = SERVO_OPEN_ANGLE;

enum ArmState {
  STATE_GRIP,       // Kẹp servo từ từ theo phản hồi lực
  STATE_LIFT,       // Động cơ bước NEMA 17 nâng cánh tay lên
  STATE_HOLD,       // Giữ vật trên cao
  STATE_LOWER,      // Động cơ bước NEMA 17 hạ cánh tay xuống
  STATE_RELEASE,    // Mở kẹp servo thả vật
  STATE_DONE        // Hoàn thành chu trình (dừng hẳn, chờ bấm RESET)
};

ArmState currentState = STATE_GRIP;
unsigned long stateTimer = 0;
unsigned long gripStepTimer = 0;

String bufferSensor2 = "";
String bufferSensor3 = "";


void quayDongCo(long soBuoc, bool chieuThuan, uint32_t minDelayUs, uint32_t startDelayUs) {
  if (soBuoc <= 0) return;

  digitalWrite(DIR_PIN, chieuThuan ? HIGH : LOW);
  delayMicroseconds(5); 

  uint32_t c_fp = startDelayUs << 10;
  uint32_t min_fp = minDelayUs << 10;
  long halfSteps = soBuoc / 2;
  long n = 0;
  long accelSteps = 0;

  for (long i = 0; i < soBuoc; i++) {
    uint32_t delayUs = c_fp >> 10;
    if (delayUs < minDelayUs) {
      delayUs = minDelayUs;
    }

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);
    if (delayUs > 5) {
      delayMicroseconds(delayUs - 5);
    }

    if (i < halfSteps && c_fp > min_fp) {
      n++;
      accelSteps = n;
      c_fp = c_fp - (2 * c_fp) / (4 * n + 1);
      if (c_fp < min_fp) {
        c_fp = min_fp;
      }
    } else if (i >= soBuoc - accelSteps && n > 0) {
      c_fp = c_fp + (2 * c_fp) / (4 * n - 1);
      n--;
    }
  }
}

void readSensors() {
  // Đọc từ Cảm biến 2 (UART1 - Chân PA10)
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      bufferSensor2.trim();
      if (bufferSensor2.length() > 0) {
        forceSensor2 = bufferSensor2.toFloat();
      }
      bufferSensor2 = "";
    } else if (c != '\r') {
      if (bufferSensor2.length() < 30) {
        bufferSensor2 += c;
      }
    }
  }

  // Đọc từ Cảm biến 3 (UART2 - Chân PA3)
  while (SerialSensor3.available() > 0) {
    char c = (char)SerialSensor3.read();
    if (c == '\n') {
      bufferSensor3.trim();
      if (bufferSensor3.length() > 0) {
        forceSensor3 = bufferSensor3.toFloat();
      }
      bufferSensor3 = "";
    } else if (c != '\r') {
      if (bufferSensor3.length() < 30) {
        bufferSensor3 += c;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);         // UART1: RX = PA10, TX = PA9
  SerialSensor3.begin(115200);  // UART2: RX = PA3

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(EN_PIN, LOW); 

  gripperServo.attach(PIN_SERVO);
  gripperServo.write(SERVO_OPEN_ANGLE);
  currentServoAngle = SERVO_OPEN_ANGLE;

  delay(2500);

  currentState = STATE_GRIP;
  gripStepTimer = millis();
}

void loop() {
  readSensors();

  switch (currentState) {
    
    case STATE_GRIP:
      // Cứ mỗi 100ms nhích servo thêm 1 độ
      if (millis() - gripStepTimer >= 100) {
        gripStepTimer = millis();

        // ĐIỀU KIỆN 1: Cả hai cảm biến đều đạt ngưỡng kẹp giữ của riêng nó
        bool bothGripped = (forceSensor2 >= TARGET_SENSOR2) && (forceSensor3 >= TARGET_SENSOR3);

        // ĐIỀU KIỆN 2 (CHỐT AN TOÀN): 1 bên bị dồn lực vượt ngưỡng tối đa (chống bóp nát)
        bool overForceProtect = (forceSensor2 >= MAX_SAFE_FORCE) || (forceSensor3 >= MAX_SAFE_FORCE);

        // ĐIỀU KIỆN 3: Đã chạm góc đóng tối đa (chặn cơ khí)
        bool maxAngleReached = (currentServoAngle >= SERVO_MAX_CLOSE);

        // NẾU THỎA MÃN BẤT KỲ ĐIỀU KIỆN NÀO -> CHUYỂN SANG NÂNG CÁNH TAY
        if (bothGripped || overForceProtect || maxAngleReached) {
          currentState = STATE_LIFT;
        } else {
          currentServoAngle++;
          gripperServo.write(currentServoAngle);
        }
      }
      break;

    case STATE_LIFT:
      // Phát xung chạy đủ số vòng nâng lên một cách chính xác
      quayDongCo(TONG_BUOC, DIR_LIFT, TOC_DO_DELAY_US, KHOI_DONG_DELAY_US);
      currentState = STATE_HOLD;
      stateTimer = millis();
      break;

    case STATE_HOLD:
      // TMC2209 duy trì dòng giữ (Holding Torque) chống tụt cánh tay trong thời gian HOLD
      if (millis() - stateTimer >= TIME_HOLD) {
        currentState = STATE_LOWER;
      }
      break;

    case STATE_LOWER:
      // Phát xung quay ngược chiều để hạ cánh tay về đúng vị trí ban đầu
      quayDongCo(TONG_BUOC, DIR_LOWER, TOC_DO_DELAY_US, KHOI_DONG_DELAY_US);
      currentState = STATE_RELEASE;
      gripperServo.write(SERVO_OPEN_ANGLE); // Mở kẹp servo để thả vật
      stateTimer = millis();
      break;

    case STATE_RELEASE:
      if (millis() - stateTimer >= 1000) { // Chờ 1 giây để servo mở hết góc
        currentServoAngle = SERVO_OPEN_ANGLE;
        currentState = STATE_DONE;
      }
      break;

    case STATE_DONE:
      // Hoàn thành chu trình.
      break;
  }
}
