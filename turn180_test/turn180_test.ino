/*
 * 180 turn test for the TI-RSLK (MSP-EXP432P401R): one encoder-counted spin, then stop.
 * Same spin as the 180 in line_follower_split.ino, so TURN_SPEED / TURN_COUNTS tuned
 * here can be copied straight back.
 *
 *   Power on -> 1 s later it spins left in place until the wheels average TURN_COUNTS
 *   encoder counts, then stops. Press reset to run it again.
 *
 *   RGB blue  = spinning
 *   RGB green = done (red = hit the timeout: a wheel stalled or an encoder is dead)
 *
 * Serial (9600) prints, every 1 s, the counts when the motors were cut and the counts
 * now that the car has coasted to a stop, so you can see how much it overshoots after the cut.
 * Turns too far -> lower TURN_COUNTS. Not far enough -> raise it.
 */

#include <ECE3.h>

const int  TURN_SPEED      = 255;   // PWM for each wheel during the spin
const long TURN_COUNTS     = 290;   // encoder counts per wheel for the 180 (lower = turns less)
const unsigned long START_DELAY_MS  = 1000;  // after power-on
const unsigned long TURN_TIMEOUT_MS = 4000;  // in case the wheels stall or an encoder is dead
const unsigned long COAST_MS        = 1000;  // wait this long after the cut before the final read

const int LEFT_NSLP  = 31;  // P3.7
const int LEFT_DIR   = 29;  // P5.4
const int LEFT_PWM   = 40;  // P2.7
const int RIGHT_NSLP = 11;  // P3.6
const int RIGHT_DIR  = 30;  // P5.5
const int RIGHT_PWM  = 39;  // P2.6

void setMotor(int dirPin, int pwmPin, int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(dirPin, speed >= 0 ? LOW : HIGH);  // LOW = forward
  analogWrite(pwmPin, abs(speed));
}

void drive(int left, int right) {
  setMotor(LEFT_DIR, LEFT_PWM, left);
  setMotor(RIGHT_DIR, RIGHT_PWM, right);
}

long cutLeft = 0, cutRight = 0;  // counts when the motors were cut
unsigned long spinMs = 0;
bool timedOut = false;

void printCounts(const char *label, long l, long r) {
  Serial.print(label);
  Serial.print("  left=");
  Serial.print(l);
  Serial.print("  right=");
  Serial.print(r);
  Serial.print("  avg=");
  Serial.println((labs(l) + labs(r)) / 2);
}

void setup() {
  ECE3_Init();
  Serial.begin(9600);

  pinMode(LEFT_NSLP, OUTPUT);
  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_NSLP, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  digitalWrite(LEFT_NSLP, HIGH);
  digitalWrite(RIGHT_NSLP, HIGH);
  drive(0, 0);

  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);

  // millis() counts from reset, so this is START_DELAY_MS after power-on
  while (millis() < START_DELAY_MS) delay(1);

  resetEncoderCount_left();
  resetEncoderCount_right();
  digitalWrite(BLUE_LED, HIGH);
  drive(-TURN_SPEED, TURN_SPEED);  // spin left in place
  unsigned long startMs = millis();

  while ((labs(getEncoderCount_left()) + labs(getEncoderCount_right())) / 2 < TURN_COUNTS) {
    if (millis() - startMs > TURN_TIMEOUT_MS) { timedOut = true; break; }
  }
  drive(0, 0);
  cutLeft = getEncoderCount_left();
  cutRight = getEncoderCount_right();
  spinMs = millis() - startMs;
  digitalWrite(BLUE_LED, LOW);
  digitalWrite(timedOut ? RED_LED : GREEN_LED, HIGH);
  delay(COAST_MS);
}

// Repeats every second so it's there whenever Serial Monitor is opened
void loop() {
  Serial.print("Target ");
  Serial.print(TURN_COUNTS);
  Serial.print(" counts at PWM ");
  Serial.print(TURN_SPEED);
  Serial.print(", spin took ");
  Serial.print(spinMs);
  Serial.println(timedOut ? " ms (TIMED OUT)" : " ms");
  printCounts("at cut:   ", cutLeft, cutRight);
  printCounts("stopped:  ", getEncoderCount_left(), getEncoderCount_right());
  Serial.println();
  delay(1000);
}
