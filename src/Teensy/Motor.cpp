#include <Arduino.h>
#include <TimerThree.h>
#include "Motor.h"
#include "Sensor.h"
#include <avr/eeprom.h>

Motor::Motor() {}
Motor::~Motor() {}

extern long loopcounter;

// ---- Speed curves (see Motor.h) ----
static const uint8_t CURVE_SPEED[CURVE_POINTS] = {0, 36, 73, 109, 146, 182, 219, 255};
static uint16_t curve[CURVE_TABLES][CURVE_POINTS];   // left fwd, right fwd, left back, right back

#define CURVE_MAGIC     0x4D44                   // "MD" (0x4D43 = the older two-table version: not loaded)
#define CURVE_EEPROM    ((void*)0)               // EEPROM address (nothing else uses the EEPROM)
struct CurveStore { uint16_t magic; uint16_t duty[CURVE_TABLES][CURVE_POINTS]; uint16_t sum; };

static uint16_t curveSum(const CurveStore& c) {
  uint16_t s = c.magic;
  for (int w = 0; w < CURVE_TABLES; w++)
    for (int k = 0; k < CURVE_POINTS; k++) s = (uint16_t)(s * 31 + c.duty[w][k]);
  return s;
}

void motorCurve_defaults() {
  for (int w = 0; w < CURVE_TABLES; w++)
    for (int k = 0; k < CURVE_POINTS; k++) curve[w][k] = map(CURVE_SPEED[k], 0, 255, 20, 512);
}

bool motorCurve_load() {
  CurveStore c;
  eeprom_read_block(&c, CURVE_EEPROM, sizeof(c));
  if (c.magic != CURVE_MAGIC || c.sum != curveSum(c)) { motorCurve_defaults(); return false; }
  for (int w = 0; w < CURVE_TABLES; w++)
    for (int k = 0; k < CURVE_POINTS; k++) curve[w][k] = min(c.duty[w][k], (uint16_t)MOTOR_MAX_DUTY);
  return true;
}

void motorCurve_save() {
  CurveStore c;
  c.magic = CURVE_MAGIC;
  memcpy(c.duty, curve, sizeof(curve));
  c.sum = curveSum(c);
  eeprom_update_block(&c, CURVE_EEPROM, sizeof(c));
}

bool motorCurve_set(int table, int point, int duty) {
  if (table < 0 || table >= CURVE_TABLES || point < 0 || point >= CURVE_POINTS || duty < 0 || duty > MOTOR_MAX_DUTY) return false;
  curve[table][point] = duty;
  return true;
}

void motorCurve_print() {
  static const char* const NAME[CURVE_TABLES] = {"Curve L (fwd): ", "Curve R (fwd): ", "Curve l (back):", "Curve r (back):"};
  for (int w = 0; w < CURVE_TABLES; w++) {
    Serial.print(NAME[w]);
    for (int k = 0; k < CURVE_POINTS; k++) { Serial.print(' '); Serial.print(curve[w][k]); }
    Serial.println();
  }
}

// PWM duty for a speed of -255..255, not 0 (interpolated in the table of the wheel and direction)
static unsigned int curveDuty(int wheel, int speed) {
  int t = wheel;
  if (speed < 0) { speed = -speed; t += 2; }
  if (speed > 255) speed = 255;
  int k = 0;
  while (k < CURVE_POINTS - 2 && speed > CURVE_SPEED[k + 1]) k++;
  long d0 = curve[t][k], d1 = curve[t][k + 1];
  long d = d0 + (d1 - d0) * (speed - CURVE_SPEED[k]) / (CURVE_SPEED[k + 1] - CURVE_SPEED[k]);
  return (unsigned int)constrain(d, 0L, (long)MOTOR_MAX_DUTY);
}

void Motor::init() {
    Timer3.initialize(100);   // 100us period = 10kHz frequency for PWM pins  
    Timer3.pwm(RightPWMPin, 0);
    Timer3.pwm(LeftPWMPin, 0);

    pinMode(RightBackwardPin, OUTPUT);
    pinMode(RightForwardPin, OUTPUT);
    pinMode(RightPWMPin, OUTPUT);

    pinMode(LeftForwardPin, OUTPUT);
    pinMode(LeftBackwardPin, OUTPUT);
    pinMode(LeftPWMPin, OUTPUT);

    intendedLeftSpeed=leftSpeed=0;
    intendedRightSpeed=rightSpeed=0;
    intendedDuration=0;

    motorCurve_load();
}


void Motor::updateMotors()
{
  bool leftSpeedReached=false,rightSpeedReached=false;
    
  if (intendedLeftSpeed >= leftSpeed+ACCEL_STEP) leftSpeed += ACCEL_STEP;
  else if (intendedLeftSpeed <= leftSpeed-ACCEL_STEP) leftSpeed -= ACCEL_STEP;
  else leftSpeedReached=true;

  if (intendedRightSpeed >= rightSpeed+ACCEL_STEP) rightSpeed += ACCEL_STEP;
  else if (intendedRightSpeed <= rightSpeed-ACCEL_STEP) rightSpeed -= ACCEL_STEP;
  else rightSpeedReached=true;

  if (leftSpeedReached && rightSpeedReached && (intendedDuration>0)) {
      intendedDuration--;
      if (!intendedDuration) {
        intendedLeftSpeed=0;
        intendedRightSpeed=0;
    }
  }

  handleObstacles();
  
  if (leftSpeed == 0) { digitalWrite(LeftForwardPin, LOW); digitalWrite(LeftBackwardPin, LOW); }
  else if (leftSpeed > MOVE_THRESHOLD)  { digitalWrite(LeftBackwardPin, LOW); digitalWrite(LeftForwardPin, HIGH); }
  else if (leftSpeed < -MOVE_THRESHOLD) { digitalWrite(LeftForwardPin, LOW); digitalWrite(LeftBackwardPin, HIGH); }
  
  if (rightSpeed == 0) { digitalWrite(RightForwardPin, LOW); digitalWrite(RightBackwardPin, LOW); }
  else if (rightSpeed > MOVE_THRESHOLD)  { digitalWrite(RightBackwardPin, LOW); digitalWrite(RightForwardPin, HIGH); }
  else if (rightSpeed < -MOVE_THRESHOLD) { digitalWrite(RightForwardPin, LOW); digitalWrite(RightBackwardPin, HIGH); }

  // speed -> PWM duty through each wheel's speed curve (calibrated by "motorcal" on the PathFollower)
  if (rightSpeed) Timer3.pwm(RightPWMPin, curveDuty(1, rightSpeed));
  else Timer3.pwm(RightPWMPin,0);

  if (leftSpeed) Timer3.pwm(LeftPWMPin, curveDuty(0, leftSpeed));
  else Timer3.pwm(LeftPWMPin,0);

  if (PRINT_MOTORSPEED_MESSAGES) {
    if (((loopcounter % 3) == 0) && (leftSpeed || rightSpeed))
      Serial.printf("Speed: %d/%d\n",rightSpeed,leftSpeed);
  }
}


void Motor::stop()
{
    analogWrite(LeftPWMPin, 0);
    analogWrite(RightPWMPin, 0);

    digitalWrite(LeftForwardPin, LOW);
    digitalWrite(RightBackwardPin, LOW);
    digitalWrite(LeftBackwardPin, LOW);
    digitalWrite(RightForwardPin, LOW);

    intendedLeftSpeed=leftSpeed=0;
    intendedRightSpeed=rightSpeed=0;
    intendedDuration=0;
}

void Motor::drive(int left, int right, int duration) {
   intendedRightSpeed=right;
   intendedLeftSpeed=left;
   intendedDuration=duration;
}

int Motor::handleObstacles() {
    int triggered=0;

    if (Sensors.isIRSensorRightTriggered()) {
      triggered=1;
      if (rightSpeed>0) rightSpeed=0;
      if (PRINT_SENSOR_MESSAGES) {
         if ((loopcounter % 10) == 0) Serial.printf("Right %04d ",Sensors.getIRSensorRightValue());
      }
    }
    if (Sensors.isIRSensorLeftTriggered()) {
      triggered=1;
      if (leftSpeed>0) leftSpeed=0;
      if (PRINT_SENSOR_MESSAGES) {
         if ((loopcounter % 10) == 0) Serial.printf("Left %04d ",Sensors.getIRSensorLeftValue());
      }
    }
    if (Sensors.isIRSensorMiddleTriggered()) {
      triggered=1;
      if (rightSpeed>0) rightSpeed=0;
      if (leftSpeed>0) leftSpeed=0;
      if (PRINT_SENSOR_MESSAGES) {
         if ((loopcounter % 10) == 0) Serial.printf("Middle %04d ",Sensors.getIRSensorMiddleValue());
      }
    }
    if (PRINT_SENSOR_MESSAGES) {
      if (((loopcounter % 10) == 0) && triggered) Serial.println("");
    }

    return(triggered);
}
