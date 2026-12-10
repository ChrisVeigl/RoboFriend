#include <Arduino.h>
#include "Motor.h"
#include "Sensor.h"
#include "SerialCommand.h"

SerialCommand SCmd;   // The demo SerialCommand object

void drive()
{
  int left=0,right=0,duration=-1;  
  char *arg; 

  arg = SCmd.next(); 
  if (arg != NULL) {
    left=atoi(arg);    // Converts a char string to an integer
  } 
  arg = SCmd.next(); 
  if (arg != NULL)  {
    right=atoi(arg);
  } 
  arg = SCmd.next(); 
  if (arg != NULL)  {
    duration=atoi(arg); 
  } 
  Motors.drive(left,right,duration);
}

void report_sensorValues()
{
  Sensors.reportSensorValues();
}

void set_sensorThresholds()
{
  int left=DEFAULT_IR_LEFT_THRESHOLD;
  int middle=DEFAULT_IR_MIDDLE_THRESHOLD;
  int right=DEFAULT_IR_RIGHT_THRESHOLD;  
  char *arg; 

  arg = SCmd.next(); 
  if (arg != NULL) {
    left=atoi(arg);
  } 
  arg = SCmd.next(); 
  if (arg != NULL) {
    middle=atoi(arg);
  } 
  arg = SCmd.next(); 
  if (arg != NULL) {
    right=atoi(arg);
  } 
  Sensors.setSensorThresholds(left,middle,right);
}

// C L|R|l|r <point> <duty> | C S | C E | C X | C ?   (speed curves, see Motor.h)
void motor_curve()
{
  char *arg = SCmd.next();
  if (arg == NULL) { Serial.println("C: missing argument"); return; }
  char c = arg[0];
  const char *tables = "LRlr";               // L fwd, R fwd, L back, R back
  const char *t = strchr(tables, c);
  if (c && t) {
    char *p = SCmd.next();
    char *d = SCmd.next();
    if (p == NULL || d == NULL || !motorCurve_set(t - tables, atoi(p), atoi(d)))
      Serial.println("C: bad value");
  }
  else if (c == 'S') { motorCurve_save(); Serial.println("C: saved"); }
  else if (c == 'E') { Serial.println(motorCurve_load() ? "C: loaded" : "C: no saved curve, defaults"); }
  else if (c == 'X') { motorCurve_defaults(); Serial.println("C: defaults"); }
  else if (c == '?') motorCurve_print();
  else Serial.println("C: unknown");
}

void unsupported_command() {
  Serial.println("Unsupported command");
}

void parser_init()
{
  SCmd.addCommand("D",drive);  
  SCmd.addCommand("R",report_sensorValues);  
  SCmd.addCommand("S",set_sensorThresholds);  
  SCmd.addCommand("C",motor_curve);
  SCmd.addDefaultHandler(unsupported_command);
}

void parser_processSerialCommands() {
  SCmd.readSerial(); 
}
