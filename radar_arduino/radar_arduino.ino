/*
  Spartan Echo - Ultrasonic Radar (Arduino side)
  Tech 60, SJSU - Subir Khan & Dhiryen Moorthi

  A servo sweeps an HC-SR04 ultrasonic sensor smoothly from 0 to 180 degrees and back.
  The servo never stops: its position comes from a clock (millis), and while it moves we
  take a reading every PING_EVERY_MS. For each reading we:
    1. Measure the distance to the nearest object
    2. Turn on the red LED + beep the buzzer if it is closer than WARN_CM, otherwise the green LED
       (like a car parking sensor: the closer the object, the faster the beeps)
    3. Send "angle,distance." to the laptop over USB (read by the Processing sketch)

  The laptop can also send commands back (one per line):
    S      -> sweep back and forth (the default)
    A90    -> stop and point at 90 degrees (any angle from 0 to 180)
    T6000  -> take 6000 ms for one sweep (2000 to 20000: lower = faster)
    B0     -> buzzer off (LEDs still work),  B1 -> buzzer on (the default)
*/

#include <Servo.h>

// ----- Pin connections -----
const int TRIG_PIN      = 10;  // HC-SR04 Trig
const int ECHO_PIN      = 11;  // HC-SR04 Echo
const int SERVO_PIN     = 12;  // SG90 signal (orange wire)
const int GREEN_LED_PIN = 5;   // Green LED: area clear
const int RED_LED_PIN   = 6;   // Red LED: object too close
const int BUZZER_PIN    = 9;   // Passive buzzer (needs tone(), stays silent with a plain HIGH)

// ----- Settings -----
const int WARN_CM = 30;                    // Closer than this = warning
const int MAX_CM  = 100;                   // Radar screen range (used by the display)
const unsigned long ECHO_TIMEOUT_US = 12000;  // Stop waiting for an echo after 12 ms (about 2 m)

// ----- Distance calibration -----
// Checked with a flat book at 12 in (30.5 cm) and 20 in (50.8 cm): within 1 cm, so no offset needed.
// distance_cm = echo_time_us * CM_PER_US / 2 + OFFSET_CM
const float CM_PER_US = 0.0343;  // Speed of sound at about 20 C, in cm per microsecond
const float OFFSET_CM = 0.0;     // Fixed correction added to every reading

// ----- Smooth sweep -----
const unsigned long SWEEP_MS = 6000;  // Starting time for one sweep (0 -> 180), in milliseconds
const unsigned long PING_EVERY_MS = 30;  // Take a distance reading this often
const int SERVO_MIN_US = 544;   // Servo pulse width at 0 degrees (Servo library default)
const int SERVO_MAX_US = 2400;  // Servo pulse width at 180 degrees (Servo library default)
const float MAX_TURN_DEG_PER_S = 120.0;  // Top speed when moving to a new angle (no sudden jumps)

// ----- Parking-sensor beeping -----
const int SOLID_CM = 10;        // Closer than this = buzzer stays on (no gaps)
const int FAST_BEEP_MS = 80;    // Beep speed just above SOLID_CM (fast)
const int SLOW_BEEP_MS = 400;   // Beep speed just under WARN_CM (slow)
const int BEEP_HZ = 2000;       // Pitch of the beep

Servo radarServo;

bool buzzerOn = false;                // Should the buzzer be sounding?
bool buzzerSounding = false;          // Is tone() currently playing?
unsigned long lastBeepSwitchMs = 0;   // When the buzzer last switched on/off
unsigned long lastPingMs = 0;         // When we last took a distance reading
int lastReadings[3] = {0, 0, 0};      // The three most recent raw readings (for the noise filter)

int fixedAngle = -1;                  // -1 = sweep mode, 0..180 = hold the sensor at this angle
float servoAngle = 0;                 // Where the servo is pointing right now
unsigned long sweepMs = SWEEP_MS;     // Time for one sweep (the laptop can change it)
float sweepPhase = 0;                 // Progress through one back-and-forth: 0 -> 1 going up, 1 -> 2 coming back
bool buzzerEnabled = true;            // The laptop can mute the buzzer
unsigned long lastLoopMs = 0;         // When loop() last ran
char command[8];                      // Command being received from the laptop
int commandLength = 0;

// Helper functions (written below loop)
void readCommands();
void runCommand();
float turnToward(float target, float dtMs);
float sweepAngle(float dtMs);
int measureDistanceCm();
int filteredDistanceCm();
int middleOfThree(int a, int b, int c);
void updateAlerts(int distance);
void updateBuzzer(int distance);

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  radarServo.attach(SERVO_PIN);
  Serial.begin(9600);  // Must match the baud rate in the Processing sketch

  // Startup check: two short beeps + red LED flashes, so you know the buzzer works
  for (int i = 0; i < 2; i++) {
    digitalWrite(RED_LED_PIN, HIGH);
    tone(BUZZER_PIN, BEEP_HZ);
    delay(120);
    digitalWrite(RED_LED_PIN, LOW);
    noTone(BUZZER_PIN);
    delay(120);
  }
  lastLoopMs = millis();  // Start the sweep clock now (not counting the startup beeps)
}

void loop() {
  // How long since the last loop (used to move the servo at a steady speed)
  unsigned long now = millis();
  float dtMs = now - lastLoopMs;
  lastLoopMs = now;

  // 0. Check for a command from the laptop (sweep, hold an angle, speed, buzzer)
  readCommands();

  // 1. Move the servo: in sweep mode along the sweep, otherwise to the fixed angle.
  //    turnToward() limits the speed, so switching modes never makes the servo jump.
  //    writeMicroseconds gives much finer steps than write(degrees), so the motion is smooth.
  float target = (fixedAngle < 0) ? sweepAngle(dtMs) : fixedAngle;
  float angle = turnToward(target, dtMs);
  radarServo.writeMicroseconds(SERVO_MIN_US + angle * (SERVO_MAX_US - SERVO_MIN_US) / 180.0);

  // 2. Every PING_EVERY_MS, take a reading while the servo keeps moving.
  if (millis() - lastPingMs >= PING_EVERY_MS) {
    lastPingMs = millis();

    int distance = filteredDistanceCm();
    updateAlerts(distance);

    // Message format: angle,distance.   (the period marks the end of a message)
    Serial.print((int)(angle + 0.5));  // Round to the nearest whole degree
    Serial.print(",");
    Serial.print(distance);
    Serial.print(".");
  }
}

// Reads characters from the laptop. A full line is one command.
void readCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      command[commandLength] = '\0';
      runCommand();
      commandLength = 0;
    } else if (commandLength < (int)sizeof(command) - 1) {
      command[commandLength++] = c;
    }
  }
}

// "S" = sweep, "A90" = hold at 90 degrees, "T6000" = sweep time, "B0"/"B1" = buzzer off/on
void runCommand() {
  if (command[0] == 'S') {
    if (fixedAngle >= 0) {
      // Start the sweep from where the sensor is pointing now (no jump back to 0).
      // This is sweepAngle() worked backwards: angle -> progress.
      sweepPhase = acos(1.0 - 2.0 * servoAngle / 180.0) / PI;
    }
    fixedAngle = -1;
  } else if (command[0] == 'A') {
    int a = atoi(command + 1);
    if (a >= 0 && a <= 180) fixedAngle = a;
  } else if (command[0] == 'T') {
    long ms = atol(command + 1);
    if (ms >= 2000 && ms <= 20000) sweepMs = ms;
  } else if (command[0] == 'B') {
    buzzerEnabled = (command[1] == '1');
  }
}

// Moves servoAngle toward target, but no faster than MAX_TURN_DEG_PER_S.
float turnToward(float target, float dtMs) {
  float maxStep = MAX_TURN_DEG_PER_S * dtMs / 1000.0;
  if (target > servoAngle + maxStep) {
    servoAngle += maxStep;
  } else if (target < servoAngle - maxStep) {
    servoAngle -= maxStep;
  } else {
    servoAngle = target;
  }
  return servoAngle;
}

// Where the servo should point now (0 to 180 degrees) while sweeping.
// It goes 0 -> 180 in sweepMs, then 180 -> 0 in sweepMs, and repeats.
// sweepPhase moves forward a little every loop, so changing sweepMs only changes the speed
// (the sensor never jumps to a new spot).
// The cosine eases the speed down near each end, so the sensor turns around
// gently instead of snapping back (kinder to the servo and the sensor holder).
float sweepAngle(float dtMs) {
  sweepPhase += dtMs / sweepMs;
  while (sweepPhase >= 2.0) {
    sweepPhase -= 2.0;                          // Finished one back-and-forth: start again
  }
  float progress = sweepPhase;                  // 0 -> 1 going up
  if (progress > 1.0) {
    progress = 2.0 - progress;                  // Coming back: 1 -> 0
  }
  return (1.0 - cos(progress * PI)) / 2.0 * 180.0;
}

// Returns the distance in cm, or 0 if no echo came back (nothing detected).
int measureDistanceCm() {
  // Send a 10 microsecond pulse on Trig to fire the ultrasonic burst
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Echo stays HIGH for as long as the sound took to go out and come back
  unsigned long echoTimeUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (echoTimeUs == 0) {
    return 0;  // Timed out: no object in range
  }

  // Sound travels CM_PER_US cm per microsecond. Divide by 2 because it goes there AND back.
  // Adding 0.5 before converting to int rounds to the nearest cm (instead of always rounding down).
  float cm = echoTimeUs * CM_PER_US / 2 + OFFSET_CM;
  if (cm < 1) {
    return 0;
  }
  return (int)(cm + 0.5);
}

// Takes a new reading and returns the middle value of the last three.
// One bad ping (a missed echo or a stray reflection) can't change the result by itself.
int filteredDistanceCm() {
  lastReadings[0] = lastReadings[1];
  lastReadings[1] = lastReadings[2];
  lastReadings[2] = measureDistanceCm();
  return middleOfThree(lastReadings[0], lastReadings[1], lastReadings[2]);
}

int middleOfThree(int a, int b, int c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// Red LED + buzzer when an object is close, green LED otherwise.
void updateAlerts(int distance) {
  bool tooClose = (distance > 0 && distance < WARN_CM);

  digitalWrite(RED_LED_PIN, tooClose ? HIGH : LOW);
  digitalWrite(GREEN_LED_PIN, tooClose ? LOW : HIGH);
  updateBuzzer(distance);
}

// Parking-sensor style buzzer:
//   30 cm or more (or nothing) -> silent
//   10 to 29 cm               -> beeps, faster as the object gets closer
//   under 10 cm               -> solid tone
//   muted by the laptop (B0)   -> silent
void updateBuzzer(int distance) {
  if (!buzzerEnabled || distance == 0 || distance >= WARN_CM) {
    buzzerOn = false;
  } else if (distance < SOLID_CM) {
    buzzerOn = true;
  } else {
    // Turn the distance into a wait time: 10 cm -> 80 ms, 30 cm -> 400 ms
    unsigned long beepMs = map(distance, SOLID_CM, WARN_CM, FAST_BEEP_MS, SLOW_BEEP_MS);

    // Once that much time has passed, flip the buzzer (on -> off, or off -> on)
    if (millis() - lastBeepSwitchMs >= beepMs) {
      buzzerOn = !buzzerOn;
      lastBeepSwitchMs = millis();
    }
  }

  // A passive buzzer needs a tone, not just HIGH. Only start/stop it when the state
  // changes: calling tone() over and over would restart it and make it click.
  if (buzzerOn && !buzzerSounding) {
    tone(BUZZER_PIN, BEEP_HZ);
    buzzerSounding = true;
  } else if (!buzzerOn && buzzerSounding) {
    noTone(BUZZER_PIN);
    buzzerSounding = false;
  }
}
