/*
  Spartan Echo - Radar Display (Processing side)
  Tech 60, SJSU - Subir Khan & Dhiryen Moorthi

  Reads "angle,distance." messages from the Arduino over USB
  and draws a live radar screen.

  IMPORTANT: Close the Arduino IDE Serial Monitor before running this.
  Only one program can use the serial port at a time.
*/

import processing.serial.*;

// ----- Serial port -----
// The sketch finds the Arduino's USB port by itself (see pickPort below).
// If it picks the wrong one, the console prints a numbered list of ports:
// change PORT_INDEX to the number of your Arduino's port.
//   Windows: usually "COM3", "COM4", ...
//   Mac:     usually "/dev/cu.usbmodem...", "/dev/cu.usbserial-..." or "/dev/cu.wchusbserial-..."
final int PORT_INDEX = 0;
final int BAUD_RATE  = 9600;  // Must match Serial.begin() in the Arduino sketch

// ----- Radar settings -----
final int MAX_CM  = 100;  // Outer ring of the radar
final int WARN_CM = 30;   // Closer than this = "OBJECT CLOSE"
final int MIN_CM  = 2;    // The HC-SR04 can't measure closer than this

final int FADE_MS    = 4000;  // A detected dot fades out over this many milliseconds
final int AGREE_CM   = 10;    // Two readings in a row must agree this closely to count (filters noise)
final int TRAIL_DEG  = 25;    // Length of the fading glow behind the sweep line
final int HOLD_MS    = 400;   // Keep showing the last distance this long after the object is lost

// ----- Colors -----
final color BACKGROUND = color(2, 12, 4);
final color GRID       = color(0, 120, 40);
final color LABEL      = color(70, 190, 100);
final color SWEEP      = color(90, 255, 120);
final color OBJECT     = color(255, 60, 50);

Serial port;

int currentAngle = 0;        // Latest angle from the Arduino
float shownAngle = 0;        // Angle of the sweep line on screen (glides toward currentAngle)
int sweepDirection = 1;      // +1 while the angle is going up, -1 while going down

int lastDistance = 0;        // Previous raw reading, used to filter out one-off noise
int shownDistance = 0;       // Distance shown in the info panel (0 = nothing in range)
int shownDistanceAtMs = -HOLD_MS;

int[] distances = new int[181];  // Confirmed distance at each angle (0 = nothing)
int[] seenAtMs  = new int[181];  // millis() when that distance was seen

// Radar geometry (set in setup)
float centerX, centerY;  // Center of the radar (bottom middle)
float radius;            // Radius in pixels of the MAX_CM ring

void setup() {
  size(1200, 700);
  smooth(8);

  centerX = width / 2;
  centerY = height - 110;
  radius  = 480;

  // Show every available serial port in case you need to pick one by hand
  println("Available serial ports:");
  printArray(Serial.list());

  port = new Serial(this, pickPort(), BAUD_RATE);
  port.bufferUntil('.');  // Call serialEvent() each time a full message arrives
}

// Picks the Arduino's USB port automatically (Mac: cu.usbmodem / cu.usbserial / cu.wchusbserial).
// Falls back to PORT_INDEX if nothing matches (for example on Windows).
String pickPort() {
  String[] ports = Serial.list();
  for (String p : ports) {
    if (p.startsWith("/dev/cu.usbmodem") || p.startsWith("/dev/cu.usbserial") || p.startsWith("/dev/cu.wchusbserial")) {
      println("Using port: " + p);
      return p;
    }
  }
  String p = ports[PORT_INDEX];
  println("Using port: " + p);
  return p;
}

// Runs automatically whenever a message ending in '.' arrives
void serialEvent(Serial p) {
  String message = p.readStringUntil('.');
  if (message != null) {
    handleMessage(message);
  }
}

// "45,23." -> angle 45, distance 23
void handleMessage(String message) {
  message = trim(message.substring(0, message.length() - 1));
  String[] parts = split(message, ',');
  if (parts.length != 2) return;  // Ignore broken messages

  int angle = int(trim(parts[0]));
  int distance = int(trim(parts[1]));
  if (angle < 0 || angle > 180) return;

  if (angle != currentAngle) {
    sweepDirection = (angle > currentAngle) ? 1 : -1;
  }
  currentAngle = angle;

  // Only trust a reading if the one before it was about the same distance.
  // A single stray echo (a common HC-SR04 glitch) never shows up as a dot.
  boolean inRange = distance >= MIN_CM && distance <= MAX_CM;
  boolean confirmed = inRange && abs(distance - lastDistance) <= AGREE_CM;
  lastDistance = distance;

  if (confirmed) {
    distances[angle] = distance;
    seenAtMs[angle] = millis();
    shownDistance = distance;
    shownDistanceAtMs = millis();
  } else {
    distances[angle] = 0;  // Nothing here on this sweep: clear the old dot
  }
}

void draw() {
  background(BACKGROUND);

  // Glide the sweep line toward the latest angle so it moves smoothly between messages
  shownAngle += (currentAngle - shownAngle) * 0.3;

  drawGrid();
  drawSweep();
  drawObjects();
  drawInfoPanel();
}

// Converts a radar position (angle in degrees, distance in cm) to screen x/y.
// 0 degrees points right, 90 points straight up, 180 points left.
float toScreenX(float angle, float cm) {
  return centerX + cos(radians(angle)) * cm * radius / MAX_CM;
}
float toScreenY(float angle, float cm) {
  return centerY - sin(radians(angle)) * cm * radius / MAX_CM;
}

// Range rings at 25/50/75/100 cm and angle lines every 30 degrees
void drawGrid() {
  noFill();
  stroke(GRID);
  strokeWeight(1);

  for (int cm = 25; cm <= MAX_CM; cm += 25) {
    float d = 2 * cm * radius / MAX_CM;
    arc(centerX, centerY, d, d, PI, TWO_PI);
  }
  for (int angle = 0; angle <= 180; angle += 30) {
    line(centerX, centerY, toScreenX(angle, MAX_CM), toScreenY(angle, MAX_CM));
  }

  // Labels
  fill(LABEL);
  noStroke();
  textSize(13);
  textAlign(CENTER, TOP);
  for (int cm = 25; cm <= MAX_CM; cm += 25) {
    text(cm + " cm", toScreenX(0, cm), centerY + 8);
  }
  textAlign(CENTER, CENTER);
  for (int angle = 0; angle <= 180; angle += 30) {
    text(angle + "°", toScreenX(angle, MAX_CM + 7), toScreenY(angle, MAX_CM + 7));
  }
}

// Bright sweep line with a fading glow trailing behind it
void drawSweep() {
  // The glow is made of thin pie slices, one degree each, fading out behind the line.
  // (Processing measures arc angles clockwise, so our angle a becomes -a on screen.)
  noStroke();
  for (int i = 0; i < TRAIL_DEG; i++) {
    float a1 = constrain(shownAngle - sweepDirection * i, 0, 180);
    float a2 = constrain(shownAngle - sweepDirection * (i + 1), 0, 180);
    if (a1 == a2) continue;
    fill(SWEEP, map(i, 0, TRAIL_DEG, 45, 0));
    arc(centerX, centerY, 2 * radius, 2 * radius,
        -radians(max(a1, a2)), -radians(min(a1, a2)), PIE);
  }
  stroke(SWEEP);
  strokeWeight(2.5);
  strokeCap(ROUND);
  line(centerX, centerY, toScreenX(shownAngle, MAX_CM), toScreenY(shownAngle, MAX_CM));
}

// A red dot where something was detected. Dots fade out over FADE_MS.
void drawObjects() {
  noStroke();
  int now = millis();
  for (int angle = 0; angle <= 180; angle++) {
    int cm = distances[angle];
    int age = now - seenAtMs[angle];
    if (cm == 0 || age >= FADE_MS) continue;

    float strength = 1 - (float) age / FADE_MS;  // 1 = just seen, 0 = gone
    float x = toScreenX(angle, cm);
    float y = toScreenY(angle, cm);
    fill(OBJECT, 30 * strength);   // Soft glow
    circle(x, y, 18);
    fill(OBJECT, 255 * strength);  // Solid dot
    circle(x, y, 8);
  }
}

// Text at the bottom: title, angle, distance and status
void drawInfoPanel() {
  float y = height - 36;

  stroke(GRID);
  strokeWeight(1);
  line(40, height - 70, width - 40, height - 70);
  noStroke();

  textAlign(LEFT, CENTER);
  textSize(22);
  fill(SWEEP);
  text("SPARTAN ECHO", 40, y);

  fill(LABEL);
  textSize(20);
  text("Angle  " + currentAngle + "°", 330, y);

  boolean hasDistance = millis() - shownDistanceAtMs < HOLD_MS;
  text("Distance  " + (hasDistance ? shownDistance + " cm" : "--"), 540, y);

  textAlign(RIGHT, CENTER);
  textSize(22);
  if (hasDistance && shownDistance < WARN_CM) {
    fill(OBJECT);
    text("OBJECT CLOSE", width - 40, y);
  } else {
    fill(SWEEP);
    text("CLEAR", width - 40, y);
  }
}
