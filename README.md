## Code
```cpp

/* -----------------------------
   1) Pin assignments
   ----------------------------- */

const int L298_IN1 = 8;    // Motor A dir
const int L298_IN2 = 9;    // Motor A dir
const int L298_ENA = 5;    // Motor A speed (PWM)
//Three Arduino pins that go to the L298N’s inputs for “Motor A”. IN1/IN2 set direction; ENA is the PWM enable (speed).

const int L298_IN3 = 10;   // Motor B dir
const int L298_IN4 = 11;   // Motor B dir
const int L298_ENB = 6;    // Motor B speed (PWM)
//Same idea for “Motor B”. ENB is the PWM pin for the second motor.

//Ultrasonic sensors (HC-SR04).
const int TRIG_LEFT  = 2;  const int ECHO_LEFT  = 3;
const int TRIG_RIGHT = 4;  const int ECHO_RIGHT = 7;
const int TRIG_FRONT = 12; const int ECHO_FRONT = 13;
//Pin pairs for each HC-SR04: one TRIG (output) and one ECHO (input) per sensor: left, right, and front.

/* -----------------------------
   2) User-tunable parameters
   ----------------------------- */

// Drive speed
int   BASE_PWM       = 150;   // 0–255 forward speed
int   MIN_PWM        = 60;    // to avoid motor stall after scaling
float KP             = 3.0;   // proportional steering gain
//Control dials: BASE_PWM: nominal speed command. MIN_PWM: never let PWM drop below this (prevents stalls).KP: proportional gain that converts lateral error into steering correction.

// Stop & safety thresholds (cm)
int   STOP_FRONT_CM  = 20;    // stop ONLY if front <= this
int   CLOSE_WALL_CM  = 12;    // “very close” to a side wall => slow down
int   NARROW_HALL_CM = 10;    // both sides extremely close => slow more
//Distance thresholds (in centimeters) for stopping and for speed-reduction behaviors.

// Sensor timing / filtering
const unsigned long ECHO_TIMEOUT_US = 30000UL; // 30ms ≈ 5m max
const int           MEDIAN_SAMPLES  = 3;       // small filter for stability
//ECHO_TIMEOUT_US: maximum time to wait for an echo; avoids blocking forever. MEDIAN_SAMPLES: number of samples for a simple median filter to smooth readings.

/* -----------------------------
   3) Small, readable helpers
   ----------------------------- */
//Single HC-SR04 read

// Trigger one HC-SR04 reading (single shot). Returns cm, or 0 if invalid.
long readHCSR04OnceCM(int trig, int echo) {
//Function signature: read one measurement from a specific trig/echo pair; returns distance in cm or 0 if invalid.

// 10 µs trigger pulse
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
//Standard HC-SR04 trigger sequence: a 10 µs HIGH pulse after ensuring a brief LOW.

// Echo pulse width
  unsigned long dur = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
//Measure how long the ECHO pin stays HIGH (microseconds), with a timeout.

  if (dur == 0) return 0;          // timeout => invalid
//If it timed out, signal an invalid reading.

  long cm = dur / 29 / 2;          // 29 µs ~ 1 cm (round trip), divide by 2 for one way
//Convert microseconds to centimeters: speed of sound ≈ 340 m/s → ~29 µs per centimeter round-trip; divide by 2 for one-way distance.

if (cm <= 0 || cm > 400) return 0;
//Reject physically unreasonable values (sensor spec is ~2–400 cm).

  return cm;
}
//Return the measured distance.

//Median-filtered read

// Take several readings and return the median (robust to outliers).
long readDistanceCM(int trig, int echo) {
  long v[MEDIAN_SAMPLES];
//Allocate a small array to store samples.

  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    v[i] = readHCSR04OnceCM(trig, echo);
    delay(10);
  }
//Take MEDIAN_SAMPLES readings with a short gap to reduce crosstalk/noise.

  // sort small array (selection)
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    for (int j = i + 1; j < MEDIAN_SAMPLES; j++) {
      if (v[j] < v[i]) { long t = v[i]; v[i] = v[j]; v[j] = t; }
    }
  }
//Simple in-place sort (selection sort), good enough for 3 items.

  return v[MEDIAN_SAMPLES / 2]; // median
}
Return the middle value (median), which is robust to outliers.

//Motor helpers

// Motor control helpers (forward only; flip wiring if directions are reversed)
void setMotorA(int pwm) {                 // Left side
  pwm = constrain(pwm, 0, 255);
  digitalWrite(L298_IN1, HIGH);
  digitalWrite(L298_IN2, LOW);
  analogWrite(L298_ENA, pwm);
}
void setMotorB(int pwm) {                 // Right side
  pwm = constrain(pwm, 0, 255);
  digitalWrite(L298_IN3, HIGH);
  digitalWrite(L298_IN4, LOW);
  analogWrite(L298_ENB, pwm);
}
//Drive Motor A/B forward at the requested speed: Clamp PWM to 0–255, Set direction pins for forward, Write PWM to ENA/ENB.

void stopNow() {
  analogWrite(L298_ENA, 0);
  analogWrite(L298_ENB, 0);
}
//Emergency/normal stop: set both motor speeds to zero.


/* ---------------------------------
   4) Setup: pins + safe idle + USB
   --------------------------------- */
void setup() {
//Arduino initialization routine.
  pinMode(L298_IN1, OUTPUT); pinMode(L298_IN2, OUTPUT); pinMode(L298_ENA, OUTPUT);
  pinMode(L298_IN3, OUTPUT); pinMode(L298_IN4, OUTPUT); pinMode(L298_ENB, OUTPUT);
//Declare all motor pins as outputs.

  pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
//Set each HC-SR04 TRIG as OUTPUT and ECHO as INPUT.
  stopNow();                   // don’t lurch on power-up
//Ensure motors are off at boot.

  Serial.begin(115200);
  Serial.println(F("Robot start: centered driving + stop at front obstacle"));
}
//Start serial for telemetry at 115200 baud and print a banner. F() macro stores the literal in flash to save RAM.


/* ---------------------------------
   5) Loop: read → decide → drive
   --------------------------------- */
void loop() {
//Main control loop: sense → decide → act.

//5.1 Read sensors with “last good” fallback
  // 5.1 Read sensors (cm), keep last good if a read fails (0)
  static long lastL = 20, lastR = 20, lastF = 50;
//Static variables remember the last valid distances across iterations; initialized to sane defaults.

  long dL = readDistanceCM(TRIG_LEFT,  ECHO_LEFT);
  long dR = readDistanceCM(TRIG_RIGHT, ECHO_RIGHT);
  long dF = readDistanceCM(TRIG_FRONT, ECHO_FRONT);
//Grab median-filtered distances for left/right/front.

  if (dL == 0) dL = lastL; else lastL = dL;
  if (dR == 0) dR = lastR; else lastR = dR;
  if (dF == 0) dF = lastF; else lastF = dF;
//If a read failed (0), reuse the last good value; otherwise update the last good.

// 5.2 Stop condition — ONLY when something is close in front
  bool obstacleAhead = (dF > 0 && dF <= STOP_FRONT_CM);
//Compute a boolean flag: valid front reading and at/inside stop threshold.

  if (obstacleAhead) {
    stopNow();
    Serial.print(F("STOP | Front=")); Serial.print(dF);
    Serial.print(F(" Left="));        Serial.print(dL);
    Serial.print(F(" Right="));       Serial.println(dR);
    delay(200);
    return; // remain stopped while condition is true
  }
//If obstacle is close: Stop motors. Log distances. Small delay for debouncing/comfort. "return" exits "loop()" early; Arduino calls loop() again immediately, so you stay stopped as long as the condition holds.

// 5.3 Proportional steering to stay centered
// Error > 0  => closer to RIGHT wall => steer left (slow left, speed right)
  float error  = (float)dL - (float)dR;
  float steer  = KP * error;
//Compute lateral error (positive if left distance > right distance). Multiply by KP to get a steering correction.

// Limit steering to keep PWM in range more often
  if (steer > 120)  steer = 120;
  if (steer < -120) steer = -120;
//Clamp the correction so it doesn’t blow PWM beyond limits too often.

  int leftPWM  = BASE_PWM - (int)steer;
  int rightPWM = BASE_PWM + (int)steer;
//Convert steering into differential wheel speeds: if you’re closer to the right wall (error>0→steer>0), slow the left and speed the right to drift left.

// 5.4 Extra caution: slow down if either wall is too close; slow more if very narrow
  int nearestWall = min(dL, dR);
  if (nearestWall < CLOSE_WALL_CM) {
    leftPWM  = (int)(leftPWM  * 0.75);
    rightPWM = (int)(rightPWM * 0.75);
  }
//If either side is “very close,” scale both PWMs down to 75% for safety.

  if (dL > 0 && dR > 0 && dL < NARROW_HALL_CM && dR < NARROW_HALL_CM) {
    leftPWM  = (int)(leftPWM  * 0.60);   // very narrow hallway => even slower
    rightPWM = (int)(rightPWM * 0.60);
  }
//If both sides are extremely close (narrow hallway), slow further to 60%.

// Avoid stalls after scaling; keep a floor
  leftPWM  = constrain(leftPWM,  MIN_PWM, 255);
  rightPWM = constrain(rightPWM, MIN_PWM, 255);
//Ensure PWM never drops below MIN_PWM (and never exceeds 255).

// 5.5 Drive and report (easy to read in Serial Monitor/Plotter)
  setMotorA(leftPWM);
  setMotorB(rightPWM);
//Command the motors with the computed speeds.

  Serial.print(F("L="));   Serial.print(dL);
  Serial.print(F(" R="));  Serial.print(dR);
  Serial.print(F(" F="));  Serial.print(dF);
  Serial.print(F(" | err="));  Serial.print(error, 1);
  Serial.print(F(" | PWM(L,R)=")); Serial.print(leftPWM); Serial.print(','); Serial.println(rightPWM);
//Emit a tidy telemetry line: distances, error, and both PWMs—great for Serial Plotter or logging.

  delay(30); // ~33 Hz control loop (smooth)
}
//Throttle the loop to about 33 Hz; smooth enough for control and prevents sensor spam.













'''
