#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SDA_PIN     8
#define SCL_PIN     9
#define SERVO_FREQ  50

#define SERVOMIN    125
#define SERVOMAX    485

// Kenh servo tren PCA9685: {Cai, Tro, Giua, Ap ut, Ut}
const uint8_t servoChannel[5] = {0, 2, 4, 6, 9};

// Goc ban dau (tu the rest)
const int homeAngle[5] = {
  150,   // CH0 - Cai
  155,   // CH2 - Tro
  60,    // CH4 - Giua
  160,   // CH6 - Ap ut
  60     // CH9 - Ut
};

// Goc khi gap (tu the power_grip)
const int activeAngle[5] = {
  75,    // CH0 - Cai
  20,    // CH2 - Tro
  180,   // CH4 - Giua
  20,    // CH6 - Ap ut
  180    // CH9 - Ut
};

// Trang thai tung servo: false = Home (rest), true = Active (power_grip)
bool servoState[5] = {false, false, false, false, false};

//--------------------------------------------------

void setServoAngle(uint8_t channel, int angle)
{
  angle = constrain(angle, 0, 180);

  uint16_t pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);

  pwm.setPWM(channel, 0, pulse);
}

//--------------------------------------------------

void toggleServo(uint8_t index)
{
  servoState[index] = !servoState[index];

  int angle = servoState[index] ?
              activeAngle[index] :
              homeAngle[index];

  setServoAngle(servoChannel[index], angle);

  Serial.print("Servo CH");
  Serial.print(servoChannel[index]);
  Serial.print(" -> ");
  Serial.print(angle);
  Serial.println(" deg");
}

//--------------------------------------------------

void setup()
{
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);

  delay(500);

  // Dua toan bo servo ve vi tri ban dau
  for (int i = 0; i < 5; i++)
  {
    setServoAngle(servoChannel[i], homeAngle[i]);
  }

  Serial.println("================================");
  Serial.println("Servo Toggle Control (ESP32-S3)");
  Serial.println("================================");
  Serial.println("Nhan phim:");
  Serial.println("1 -> Servo CH0 (Cai)");
  Serial.println("2 -> Servo CH2 (Tro)");
  Serial.println("3 -> Servo CH4 (Giua)");
  Serial.println("4 -> Servo CH6 (Ap ut)");
  Serial.println("5 -> Servo CH9 (Ut)");
  Serial.println();
}

//--------------------------------------------------

void loop()
{
  while (Serial.available())
  {
    char cmd = Serial.read();

    switch (cmd)
    {
      case '1':
        toggleServo(0);
        break;

      case '2':
        toggleServo(1);
        break;

      case '3':
        toggleServo(2);
        break;

      case '4':
        toggleServo(3);
        break;

      case '5':
        toggleServo(4);
        break;
    }
  }
}
