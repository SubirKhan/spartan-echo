/*
  Spartan Echo - Ultrasonic Radar (Arduino side)
  Tech 60, SJSU - Subir Khan & Dhiryen Moorthi

  A servo sweeps an HC-SR04 ultrasonic sensor from 0 to 180 degrees and back.
  At each degree we:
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
const int BUZZER_PIN    = 9;   // Buzzer (+ leg). Works with the active OR passive buzzer

// ----- Settings -----
const int WARN_CM = 30;                    // Closer than this = warning
const int MAX_CM  = 100;                   // Radar screen range (used by the display)
const int STEP_DELAY_MS = 25;              // Time for the servo to reach each new angle
const unsigned long ECHO_TIMEOUT_US = 30000;  // Stop waiting for an echo after 30 ms

// ----- Parking-sensor beeping -----
const int SOLID_CM = 10;        // Closer than this = buzzer stays on (no gaps)
const int FAST_BEEP_MS = 80;    // Beep speed just above SOLID_CM (fast)
const int SLOW_BEEP_MS = 400;   // Beep speed just under WARN_CM (slow)
const int BEEP_HZ = 2000;       // Buzzer pitch. tone() makes a passive buzzer sound too
                                // (tone() uses Timer2, so it doesn't clash with the servo on Timer1)

Servo radarServo;

bool buzzerOn = false;                // Is the buzzer currently sounding?
unsigned long lastBeepSwitchMs = 0;   // When the buzzer last switched on/off

// Helper functions (written below loop)
void scanAt(int angle);
int measureDistanceCm();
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

  // Startup check: two short beeps + red LED flash, so you know the buzzer works
  for (int i = 0; i < 2; i++) {
    digitalWrite(RED_LED_PIN, HIGH);
    tone(BUZZER_PIN, BEEP_HZ);
    delay(120);
    digitalWrite(RED_LED_PIN, LOW);
    noTone(BUZZER_PIN);
    delay(120);
  }
}

void loop() {
  // Sweep left to right: 0 -> 180 degrees
  for (int angle = 0; angle <= 180; angle++) {
    scanAt(angle);
  }
  // Sweep back right to left: 180 -> 0 degrees
  for (int angle = 180; angle >= 0; angle--) {
    scanAt(angle);
  }
}

// Move the servo to one angle, measure, update alerts and report to the laptop.
void scanAt(int angle) {
  radarServo.write(angle);
  delay(STEP_DELAY_MS);

  int distance = measureDistanceCm();
  updateAlerts(distance);

  // Message format: angle,distance.   (the period marks the end of a message)
  Serial.print(angle);
  Serial.print(",");
  Serial.print(distance);
  Serial.print(".");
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

  // Sound travels 0.034 cm per microsecond. Divide by 2 because it goes there AND back.
  return echoTimeUs * 0.034 / 2;
}

// Red LED + buzzer when an object is close, green LED otherwise.
void updateAlerts(int distance) {
  // Only warn after 2 close readings in a row, so one stray echo
  // doesn't make the buzzer chirp at random.
  static int closeReadings = 0;
  if (distance > 0 && distance < WARN_CM) closeReadings++;
  else                                    closeReadings = 0;
  bool tooClose = (closeReadings >= 2);
  if (!tooClose) distance = 0;  // Keep the buzzer quiet too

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

  // Only touch the buzzer when it needs to change, so the tone stays clean
  static bool sounding = false;
  if (buzzerOn && !sounding)  tone(BUZZER_PIN, BEEP_HZ);
  if (!buzzerOn && sounding)  noTone(BUZZER_PIN);
  sounding = buzzerOn;
}
