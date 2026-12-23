// По умолчанию датчик мотора подключен к SPI1
// Используется STM32duino 3.1.0
// Используется библиотека SimpleFOC 2.4.0
// Инструкция по работе с BLDC двигателем: https://docs.simplefoc.com/bldcmotor
// Pinout BLDC driver: https://vbcores.ru/hardware/bldc-driver/

#include <VBCoreG4_arduino_system.h>
#include <SimpleFOC.h>

#define NSLEEP PB3
#define NFAULT PB5

// 0 — SPI1, 1 — SPI3
#define USE_SPI3 0

constexpr float SUPPLY_VOLTAGE = 24.0f;
constexpr float VOLTAGE_LIMIT = 12.0f;
constexpr long PWM_FREQ = 20000;
constexpr uint32_t FOC_FREQ = 1500;

// Количество пар полюсов двигателя
BLDCMotor motor = BLDCMotor(14);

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

// Таймер управления двигателем
HardwareTimer *timer = new HardwareTimer(TIM7);

// Заданное напряжение
volatile float target_voltage = 0.0f;

// Флаг ошибки драйвера
volatile bool driver_fault = false;

// Управление через Serial
Commander command = Commander(Serial);


void doTarget(char* cmd) {
  float value = target_voltage;

  command.scalar(&value, cmd);

  if (value >= -VOLTAGE_LIMIT && value <= VOLTAGE_LIMIT) {
    target_voltage = value;
  }
  else {
    Serial.println("Target voltage out of range");
  }
}


void stopWithError(const char* message) {
  digitalWrite(NSLEEP, LOW);

  Serial.println(message);

  while (true) {
    delay(1000);
  }
}


void FOC_func() {
  if (digitalRead(NFAULT) == LOW) {
    digitalWrite(NSLEEP, LOW);
    driver_fault = true;
  }

  if (driver_fault) {
    return;
  }

  motor.loopFOC();
  motor.move(target_voltage);
}


void setup() {
  Serial.begin(115200);
  motor.useMonitoring(Serial);

  pinMode(NFAULT, INPUT_PULLUP);
  pinMode(NSLEEP, OUTPUT);

  digitalWrite(NSLEEP, LOW);

  // Инициализация датчика положения
  sensor.init(&sensor_spi);
  motor.linkSensor(&sensor);

  // Инициализация драйвера
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.pwm_frequency = PWM_FREQ;

  if (!driver.init()) {
    stopWithError("Driver initialization failed");
  }

  driver.disable();
  motor.linkDriver(&driver);

  // Включение драйвера
  digitalWrite(NSLEEP, HIGH);
  delay(10);

  if (digitalRead(NFAULT) == LOW) {
    stopWithError("DRV8328B fault");
  }

  // Настройка двигателя
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;

  motor.voltage_limit = VOLTAGE_LIMIT;

  // Инициализация двигателя
  if (!motor.init()) {
    stopWithError("Motor initialization failed");
  }

  // Калибровка и инициализация FOC
  if (!motor.initFOC()) {
    stopWithError("FOC initialization failed");
  }

  if (digitalRead(NFAULT) == LOW) {
    stopWithError("DRV8328B fault");
  }

  motor.move(0.0f);

  // Настройка команды управления
  command.add('T', doTarget, "target voltage");

  // Настройка таймера FOC
  timer->pause();
  timer->setOverflow(FOC_FREQ, HERTZ_FORMAT);
  timer->attachInterrupt(FOC_func);
  timer->refresh();
  timer->resume();

  Serial.println("Motor ready");
  Serial.println("Enter target voltage, for example T1");
}


void loop() {
  if (driver_fault) {
    timer->pause();
    motor.disable();
    stopWithError("DRV8328B fault");
  }

  command.run();
}