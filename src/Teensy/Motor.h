
#define PRINT_MOTORSPEED_MESSAGES 0
#define PRINT_SENSOR_MESSAGES     0

/* Motor pins right (forward/backward swapped for the new motors: "D 255 255" drove backwards) */
#define RightBackwardPin 11
#define RightForwardPin  10
#define RightPWMPin      14

/* Motor pins left (swapped as well) */
#define LeftForwardPin   13
#define LeftBackwardPin  12
#define LeftPWMPin       15

#define STEPLENGTH      50
#define STEPLENGTH_TURN 20
#define ACCEL_STEP      2
#define MOVE_THRESHOLD  ACCEL_STEP*2

/* Speed curve per wheel: speed 0..255 -> PWM duty 0..1023 (Timer3), a table of CURVE_POINTS duties at the
   speeds 0, 36, 73, 109, 146, 182, 219, 255, linearly interpolated in between. Speed 0 is always off.
   Default: the old linear mapping 20..512. "motorcal" on the PathFollower (ESP32) measures both motors and
   sends tables that make them equally fast; they are stored in the EEPROM.
   Serial command "C" (one line per value, the parser takes at most 15 characters):
     C L <point> <duty>   set a point of the left table (point 0..7, duty 0..MOTOR_MAX_DUTY)
     C R <point> <duty>   the same for the right table
     C S                  save both tables in the EEPROM
     C E                  load the tables from the EEPROM (the defaults if none was saved)
     C X                  default tables (not saved)
     C ?                  print both tables */
#define CURVE_POINTS    8
#define MOTOR_MAX_DUTY  512      // 50 % of the Timer3 range: the limit of the original firmware

void motorCurve_defaults();
bool motorCurve_load();
void motorCurve_save();
bool motorCurve_set(int wheel, int point, int duty);   // wheel: 0 = left, 1 = right
void motorCurve_print();

extern class Motor Motors;

class Motor {

public:
  Motor(void);
  ~Motor();

  void init();
  void stop();
  void drive (int left, int right, int duration);
  void updateMotors();

protected:

  int intendedRightSpeed;
  int intendedLeftSpeed;
  int intendedDuration;
  int rightSpeed;
  int leftSpeed;
  int handleObstacles();

};
