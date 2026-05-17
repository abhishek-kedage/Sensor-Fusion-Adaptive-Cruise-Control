#include <Servo.h>

// ======================= PIN DEFINITIONS =========================
#define TRIG1 13
#define ECHO1 12
#define TRIG2 11
#define ECHO2 10
#define TRIG_LEFT 9
#define ECHO_LEFT 8

#define LED_PIN 4

// ======================= SERVO OBJECTS ===========================
Servo ssm;      // steering
Servo esc;      // ESC

// ======================= GLOBAL CONTROL VARIABLES ================
int steering = 1500;
int throttle = 1500;

// ======================= CALIBRATION CONSTANTS ===================
const float CAL_A1 = 0.173528;
const float CAL_B1 = -7.226828;
const float CAL_A2 = 0.174439;
const float CAL_B2 = -8.503998;

// ======================= PID CONSTANTS ============================
// Throttle PID (Adaptive Cruise Control)
float Kp_t = 0.8, Ki_t = 0.04, Kd_t = 2.3;   // lowered derivative for stability
float t_int = 0, t_prev = 0;

// Steering PID (Lane Keeping)
float Kp_s = 2.0, Ki_s = 0.01, Kd_s = 1.80;  // reduced derivative
float s_int = 0, s_prev = 0;

// =================================================================
//                     SAFE ULTRASONIC FUNCTION
// =================================================================
float readUltrasonic(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);  // 30 ms timeout
  if (duration == 0) return -1;  // explicit timeout
  return duration;
}

// =================================================================
//                     PID — Throttle Control
// =================================================================
int throttleControl(float dist_mm) {
  const float target = 300.0;
  float error = dist_mm - target;
  // DEADZONE — if object is far, hold neutral
  if (dist_mm > 800) {
    t_int = 0;
    t_prev = error;
    return 1700;
  }
  // Anti-windup
  if (abs(error) < 300) t_int += error;
  if (error < 50 && error >= 0) t_int = 0;
  float d = error - t_prev;
  t_prev = error;
  float out = Kp_t * error + Ki_t * t_int + Kd_t * d;
  int pwm = 1500 + out;
  return constrain(pwm, 1400, 1700);
}

// =================================================================
//                     PID — Steering Control
// =================================================================
int steeringControl(float L, float dist) {
  float lane_error = (dist - L);
  if (abs(lane_error) < 300) s_int += lane_error;
  float d = lane_error - s_prev;
  s_prev = lane_error;
  float out = Kp_s * lane_error + Ki_s * s_int + Kd_s * d;
  int pwm = 1500 + out;
  return constrain(pwm, 1050, 1950);
}

// =================================================================
//                        SERVO SETTER
// =================================================================
void setVehicle(int steer, int speed) {
  ssm.writeMicroseconds(constrain(steer, 1050, 1950));
  esc.writeMicroseconds(constrain(speed, 1380, 1700));
}

// =================================================================
//                              SETUP
// =================================================================
void setup() {
  Serial.begin(9600);

  pinMode(TRIG1, OUTPUT);      pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);      pinMode(ECHO2, INPUT);

  pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);

  pinMode(LED_PIN, OUTPUT);

  ssm.attach(5);
  esc.attach(2);

  ssm.writeMicroseconds(1500);
  esc.writeMicroseconds(1500);

  delay(1000);
}

// ===================== FILTER STATE VARIABLES =====================
float front_filt = 300;
float left_filt  = 200;
float right_filt = 200;

// =================================================================
//                              MAIN LOOP
// =================================================================
void loop() {

  // -------- Front Sensors --------
  float p1 = readUltrasonic(TRIG1, ECHO1);
  delayMicroseconds(2000);
  float p2 = readUltrasonic(TRIG2, ECHO2);

  bool s1_valid = (p1 > 0);
  bool s2_valid = (p2 > 0);

  double d1 = (s1_valid ? p1 * CAL_A1 + CAL_B1 : -1);
  double d2 = (s2_valid ? p2 * CAL_A2 + CAL_B2 : -1);

  float front_dist;

  if (s1_valid && s2_valid) front_dist = 0.5 * (d1 + d2);
  else if (s1_valid)        front_dist = d1;
  else if (s2_valid)        front_dist = d2;
  else                      front_dist = 2000;

  // -------- Weighed Filter front distance --------
  front_filt = 0.7 * front_filt + 0.3 * front_dist;

  // -------- Lane Sensors --------
  float left_raw  = readUltrasonic(TRIG_LEFT,  ECHO_LEFT);
  float left_mm  = (left_raw  > 0 ? left_raw  * 0.17 : 200);

  // -------- Apply Controllers --------
  throttle = throttleControl(front_filt);
  steering = steeringControl(left_mm, 350);

  setVehicle(steering, throttle);

  // -------- Debug Output --------
  Serial.print("Front: "); Serial.print(front_filt);
  Serial.print(" mm | L: "); Serial.print(left_filt);
  Serial.print(" | R: "); Serial.print(right_filt);
  Serial.print(" | Steering: "); Serial.print(steering);
  Serial.print(" | Throttle: "); Serial.println(throttle);
  delay(5);  // HIGH-RESPONSE LOOP (200 Hz)
}
