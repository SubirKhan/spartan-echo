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
*/

#include <Servo.h>

// ----- Pin connections -----
const int TRIG_PIN      = 10;  // HC-SR04 Trig
const int ECHO_PIN      = 11;  // HC-SR04 Echo
const int SERVO_PIN     = 12;  // SG90 signal (orange wire)
const int GREEN_LED_PIN = 5;   // Green LED: area clear
const int RED_LED_PIN   = 6;   // Red LED: object too close
const int BUZZER_PIN    = 9;   // Active buzzer (on/off only)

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
const unsigned long SWEEP_MS = 6000;  // Time for one sweep (0 -> 180), in milliseconds
const unsigned long PING_EVERY_MS = 30;  // Take a distance reading this often
const int SERVO_MIN_US = 544;   // Servo pulse width at 0 degrees (Servo library default)
const int SERVO_MAX_US = 2400;  // Servo pulse width at 180 degrees (Servo library default)

// ----- Parking-sensor beeping -----
const int SOLID_CM = 10;        // Closer than this = buzzer stays on (no gaps)
const int FAST_BEEP_MS = 80;    // Beep speed just above SOLID_CM (fast)
const int SLOW_BEEP_MS = 400;   // Beep speed just under WARN_CM (slow)

Servo radarServo;

bool buzzerOn = false;                // Is the buzzer currently sounding?
unsigned long lastBeepSwitchMs = 0;   // When the buzzer last switched on/off
unsigned long lastPingMs = 0;         // When we last took a distance reading
int lastReadings[3] = {0, 0, 0};      // The three most recent raw readings (for the noise filter)

// Helper functions (written below loop)
float sweepAngle();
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
    digitalWrite(BUZZER_PIN, HIGH);
    delay(120);
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);
    delay(120);
  }
}

void loop() {
  // 1. Move the servo to where the clock says it should be right now.
  //    writeMicroseconds gives much finer steps than write(degrees), so the motion is smooth.
  float angle = sweepAngle();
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

// Where the servo should point right now (0 to 180 degrees), worked out from the clock.
// It goes 0 -> 180 in SWEEP_MS, then 180 -> 0 in SWEEP_MS, and repeats.
// The cosine eases the speed down near each end, so the sensor turns around
// gently instead of snapping back (kinder to the servo and the sensor holder).
float sweepAngle() {
  unsigned long t = millis() % (2 * SWEEP_MS);  // Where we are in one full back-and-forth
  float progress = (float)t / SWEEP_MS;         // 0 -> 2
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
void updateBuzzer(int distance) {
  if (distance == 0 || distance >= WARN_CM) {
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

  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
}
