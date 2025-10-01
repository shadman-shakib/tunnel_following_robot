/*
  AGEN 436 — Wall-Centering Robot with Stop-at-End
  Hardware: Arduino + HC-SR04 (L, R, Front), L298N, 12V battery, LM2596 buck
  Behavior: Drive forward, stay centered between two walls, stop at track end.
  Tuning: Adjust BASE_PWM, MIN_PWM, KP, and thresholds as needed.
*/

/* -----------------------------
   1) Pin assignments (EDIT ME)
   ----------------------------- */
const int L298_IN1 = 8;    // Motor A dir
const int L298_IN2 = 9;    // Motor A dir
const int L298_ENA = 5;    // Motor A speed (PWM)

const int L298_IN3 = 10;   // Motor B dir
const int L298_IN4 = 11;   // Motor B dir
const int L298_ENB = 6;    // Motor B speed (PWM)

// Ultrasonic sensors (HC-SR04)
const int TRIG_LEFT  = 2;  const int ECHO_LEFT  = 3;
const int TRIG_RIGHT = 4;  const int ECHO_RIGHT = 7;
const int TRIG_FRONT = 12; const int ECHO_FRONT = 13;

/* -----------------------------
   2) User-tunable parameters
   ----------------------------- */
// Drive speed
int   BASE_PWM       = 150;   // 0–255 forward speed
int   MIN_PWM        = 60;    // to avoid motor stall after scaling
float KP             = 3.0;   // proportional steering gain

// Stop & safety thresholds (cm)
int   STOP_FRONT_CM  = 20;    // stop ONLY if front <= this
int   CLOSE_WALL_CM  = 12;    // “very close” to a side wall => slow down
int   NARROW_HALL_CM = 10;    // both sides extremely close => slow more

// Sensor timing / filtering
const unsigned long ECHO_TIMEOUT_US = 30000UL; // 30ms ≈ 5m max
const int           MEDIAN_SAMPLES  = 3;       // small filter for stability

/* -----------------------------
   3) Small, readable helpers
   ----------------------------- */

// Trigger one HC-SR04 reading (single shot). Returns cm, or 0 if invalid.
long readHCSR04OnceCM(int trig, int echo) {
  // 10 µs trigger pulse
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // Echo pulse width
  unsigned long dur = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
  if (dur == 0) return 0;          // timeout => invalid
  long cm = dur / 29 / 2;          // 29 µs ~ 1 cm (round trip), divide by 2 for one way
  if (cm <= 0 || cm > 400) return 0;
  return cm;
}

// Take several readings and return the median (robust to outliers).
long readDistanceCM(int trig, int echo) {
  long v[MEDIAN_SAMPLES];
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    v[i] = readHCSR04OnceCM(trig, echo);
    delay(10);
  }
  // sort small array (selection)
  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    for (int j = i + 1; j < MEDIAN_SAMPLES; j++) {
      if (v[j] < v[i]) { long t = v[i]; v[i] = v[j]; v[j] = t; }
    }
  }
  return v[MEDIAN_SAMPLES / 2]; // median
}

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

void stopNow() {
  analogWrite(L298_ENA, 0);
  analogWrite(L298_ENB, 0);
}

/* ---------------------------------
   4) Setup: pins + safe idle + USB
   --------------------------------- */
void setup() {
  pinMode(L298_IN1, OUTPUT); pinMode(L298_IN2, OUTPUT); pinMode(L298_ENA, OUTPUT);
  pinMode(L298_IN3, OUTPUT); pinMode(L298_IN4, OUTPUT); pinMode(L298_ENB, OUTPUT);

  pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);

  stopNow();                   // don’t lurch on power-up
  Serial.begin(115200);
  Serial.println(F("Robot start: centered driving + stop at front obstacle"));
}

/* ---------------------------------
   5) Loop: read → decide → drive
   --------------------------------- */
void loop() {
  // 5.1 Read sensors (cm), keep last good if a read fails (0)
  static long lastL = 20, lastR = 20, lastF = 50;

  long dL = readDistanceCM(TRIG_LEFT,  ECHO_LEFT);
  long dR = readDistanceCM(TRIG_RIGHT, ECHO_RIGHT);
  long dF = readDistanceCM(TRIG_FRONT, ECHO_FRONT);

  if (dL == 0) dL = lastL; else lastL = dL;
  if (dR == 0) dR = lastR; else lastR = dR;
  if (dF == 0) dF = lastF; else lastF = dF;

  // 5.2 Stop condition — ONLY when something is close in front
  bool obstacleAhead = (dF > 0 && dF <= STOP_FRONT_CM);
  if (obstacleAhead) {
    stopNow();
    Serial.print(F("STOP | Front=")); Serial.print(dF);
    Serial.print(F(" Left="));        Serial.print(dL);
    Serial.print(F(" Right="));       Serial.println(dR);
    delay(200);
    return; // remain stopped while condition is true
  }

  // 5.3 Proportional steering to stay centered
  // Error > 0  => closer to RIGHT wall => steer left (slow left, speed right)
  float error  = (float)dL - (float)dR;
  float steer  = KP * error;

  // Limit steering to keep PWM in range more often
  if (steer > 120)  steer = 120;
  if (steer < -120) steer = -120;

  int leftPWM  = BASE_PWM - (int)steer;
  int rightPWM = BASE_PWM + (int)steer;

  // 5.4 Extra caution: slow down if either wall is too close; slow more if very narrow
  int nearestWall = min(dL, dR);
  if (nearestWall < CLOSE_WALL_CM) {
    leftPWM  = (int)(leftPWM  * 0.75);
    rightPWM = (int)(rightPWM * 0.75);
  }
  if (dL > 0 && dR > 0 && dL < NARROW_HALL_CM && dR < NARROW_HALL_CM) {
    leftPWM  = (int)(leftPWM  * 0.60);   // very narrow hallway => even slower
    rightPWM = (int)(rightPWM * 0.60);
  }

  // Avoid stalls after scaling; keep a floor
  leftPWM  = constrain(leftPWM,  MIN_PWM, 255);
  rightPWM = constrain(rightPWM, MIN_PWM, 255);

  // 5.5 Drive and report (easy to read in Serial Monitor/Plotter)
  setMotorA(leftPWM);
  setMotorB(rightPWM);

  Serial.print(F("L="));   Serial.print(dL);
  Serial.print(F(" R="));  Serial.print(dR);
  Serial.print(F(" F="));  Serial.print(dF);
  Serial.print(F(" | err="));  Serial.print(error, 1);
  Serial.print(F(" | PWM(L,R)=")); Serial.print(leftPWM); Serial.print(','); Serial.println(rightPWM);

  delay(30); // ~33 Hz control loop (smooth)
}
