##Code
'''
/* -----------------------------
   1) Pin assignments (EDIT ME)
   ----------------------------- */
//Three Arduino pins that go to the L298N’s inputs for “Motor A”. IN1/IN2 set direction; ENA is the PWM enable (speed).
const int L298_IN1 = 8;    // Motor A dir
const int L298_IN2 = 9;    // Motor A dir
const int L298_ENA = 5;    // Motor A speed (PWM)
//Same idea for “Motor B”. ENB is the PWM pin for the second motor.
const int L298_IN3 = 10;   // Motor B dir
const int L298_IN4 = 11;   // Motor B dir
const int L298_ENB = 6;    // Motor B speed (PWM)
//Ultrasonic sensors (HC-SR04).Pin pairs for each HC-SR04: one TRIG (output) and one ECHO (input) per sensor: left, right, and front.
const int TRIG_LEFT  = 2;  const int ECHO_LEFT  = 3;
const int TRIG_RIGHT = 4;  const int ECHO_RIGHT = 7;
const int TRIG_FRONT = 12; const int ECHO_FRONT = 13;

/* -----------------------------
   2) User-tunable parameters
   ----------------------------- */
//Control dials: BASE_PWM: nominal speed command. MIN_PWM: never let PWM drop below this (prevents stalls).KP: proportional gain that converts lateral error into steering correction.
// Stop & safety thresholds (cm)
int   STOP_FRONT_CM  = 20;    // stop ONLY if front <= this
int   CLOSE_WALL_CM  = 12;    // “very close” to a side wall => slow down
int   NARROW_HALL_CM = 10;    // both sides extremely close => slow more
