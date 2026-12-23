
// По умолчанию датчик мотора подключен к SPI1
// Используется STM32duino 3.1.0
// Используется библиотека SimpleFOC 2.4.0
// Инструкция как работать с bldc двигателем https://docs.simplefoc.com/bldcmotor 
// Pinout bldc driver https://vbcores.ru/hardware/bldc-driver/

#include <VBCoreG4_arduino_system.h>
#include <SimpleFOC.h>
#include <math.h>

#define NSLEEP PB3
#define NFAULT PB5

// 0 — SPI1, 1 — SPI3
#define USE_SPI3 0

constexpr float SUPPLY_VOLTAGE = 16.0f;
constexpr float VOLTAGE_LIMIT = 4.0f;
constexpr float PWM_FREQ = 25000.0f;

BLDCMotor motor = BLDCMotor(1);
BLDCDriver3PWM driver = BLDCDriver3PWM(
    PA8, PA9, PA10,
    PB13, PB14, PB15
);

#if USE_SPI3
SPIClass sensor_spi(PC12, PC11, PC10);
MagneticSensorSPI sensor = MagneticSensorSPI(PA_15_ALT1, 14, 0x3FFF);
#else
SPIClass sensor_spi(PA7, PA6, PA5);
MagneticSensorSPI sensor = MagneticSensorSPI(PA4, 14, 0x3FFF);
#endif


void holdOpenLoopAngle(float angle, uint32_t duration_ms) {
  const uint32_t start = millis();

  do {
    motor.move(angle);
    motor.loopFOC();
    _delay(1);

  } while (millis() - start < duration_ms);
}


// Определение количества пар полюсов
int estimatePolePairs() {
  const float search_angle = 6.0f * _PI;

  holdOpenLoopAngle(0.0f, 1000);

  sensor.update();
  const float angle_begin = sensor.getAngle();

  float motor_angle = 0.0f;

  while (motor_angle < search_angle) {
    motor_angle = fminf(motor_angle + 0.01f, search_angle);

    motor.move(motor_angle);
    motor.loopFOC();

    _delay(1);
  }

  holdOpenLoopAngle(search_angle, 1000);

  sensor.update();
  const float delta_angle = sensor.getAngle() - angle_begin;

  Serial.print("Encoder angle change [rad]: ");
  Serial.println(delta_angle, 6);

  if (!isfinite(delta_angle) || delta_angle <= 0.0001f) {
    return 0;
  }

  return roundf(search_angle / delta_angle);
}


void setup() {
  Serial.begin(115200);

  pinMode(NFAULT, INPUT_PULLUP);
  pinMode(NSLEEP, OUTPUT);

  digitalWrite(NSLEEP, HIGH);

  sensor.init(&sensor_spi);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.pwm_frequency = PWM_FREQ;

  if (!driver.init()) {
    Serial.println("Driver initialization failed");
    digitalWrite(NSLEEP, LOW);
    return;
  }

  motor.linkDriver(&driver);

  motor.controller = MotionControlType::angle_openloop;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = VOLTAGE_LIMIT;

  if (!motor.init()) {
    Serial.println("Motor initialization failed");
    digitalWrite(NSLEEP, LOW);
    return;
  }

  Serial.println("Pole pairs estimator");

  int pp = estimatePolePairs();

  if (pp <= 0) {
    Serial.println("Pole pair estimation failed");

    motor.disable();
    digitalWrite(NSLEEP, LOW);

    return;
  }

  Serial.print("Estimated PP: ");
  Serial.println(pp);

  motor.pole_pairs = pp;
  motor.updateMotionControlType(MotionControlType::torque);

  if (!motor.initFOC()) {
    Serial.println("FOC initialization failed");
    digitalWrite(NSLEEP, LOW);
    return;
  }

  motor.move(2.0f);

  Serial.println("Motor ready");
  Serial.println("Enter target voltage:");
}


void serialReceiveUserCommand() {
  static String received_chars;

  while (Serial.available()) {
    char inChar = (char)Serial.read();

    if (inChar == '\n') {
      motor.target = received_chars.toFloat();

      Serial.print("Target voltage: ");
      Serial.println(motor.target);

      received_chars = "";
    }
    else if (inChar != '\r') {
      received_chars += inChar;
    }
  }
}


void loop() {
  if (motor.motor_status != FOCMotorStatus::motor_ready) {
    return;
  }

  motor.loopFOC();
  motor.move();

  serialReceiveUserCommand();
}
