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
// The sketch finds the Arduino by itself (any port with "usbserial",
// "usbmodem", "ttyUSB" or "ttyACM" in its name).
// If it can't (e.g. on Windows), it falls back to PORT_INDEX:
// the console prints a numbered list of ports - set this to your Arduino's number.
final int PORT_INDEX = 0;
final int BAUD_RATE  = 9600;  // Must match Serial.begin() in the Arduino sketch

// ----- Radar settings -----
final int MAX_CM  = 60;   // Outer ring of the radar (60 cm keeps walls/furniture off the screen)
final int WARN_CM = 30;   // Closer than this = "OBJECT CLOSE"

// ----- Afterglow -----
final int TRAIL_DEG = 25;     // How many degrees of fading green trail follow the sweep line
final int FADE_MS   = 6000;   // How long an object dot takes to fade out completely
final int MIN_GLOW  = 0;      // 0 = old dots disappear if the sweep doesn't see them again
final int NEIGHBOR_CM = 5;    // A dot only shows if the next angle saw something within this many cm (hides stray echoes)

// ----- Title bar -----
final int TITLE_BAR_H = 64;

Serial port;

int currentAngle = 0;
int currentDistance = 0;
int sweepDirection = 1;          // 1 = sweeping toward 180, -1 = sweeping back toward 0
int[] distances = new int[181];  // Last distance seen at each angle (0 = nothing)
int[] seenAtMs  = new int[181];  // When each angle was last measured (for fading)

// Radar geometry (set in setup)
float centerX, centerY;  // Center of the radar (bottom middle)
float radius;            // Radius in pixels of the MAX_CM ring

void setup() {
  size(1200, 760);
  smooth();

  centerX = width / 2;
  centerY = height - 130;
  radius  = 500;

  // Show every available serial port so you can pick the right one
  println("Available serial ports:");
  printArray(Serial.list());

  String portName = findArduinoPort();
  if (portName == null) {
    println("No Arduino found. Plug it in and run the sketch again.");
    return;
  }
  println("Using port: " + portName);
  port = new Serial(this, portName, BAUD_RATE);
  port.bufferUntil('.');  // Call serialEvent() each time a full message arrives
}

// Picks the Arduino's USB port so nobody has to set PORT_INDEX by hand.
// On a Mac, the "/dev/cu." version of the port is the one to use.
String findArduinoPort() {
  String[] ports = Serial.list();
  for (String p : ports) {
    if (p.startsWith("/dev/cu.") && (p.contains("usbserial") || p.contains("usbmodem"))) return p;
  }
  for (String p : ports) {
    if (p.contains("usbserial") || p.contains("usbmodem") || p.contains("ttyUSB") || p.contains("ttyACM")) return p;
  }
  if (PORT_INDEX < ports.length) return ports[PORT_INDEX];
  return null;
}

// Runs automatically whenever a message ending in '.' arrives
void serialEvent(Serial p) {
  String message = p.readStringUntil('.');
  if (message == null) return;

  // "45,23." -> "45,23" -> ["45", "23"]
  message = trim(message.substring(0, message.length() - 1));
  String[] parts = split(message, ',');
  if (parts.length != 2) return;  // Ignore broken messages

  int angle = int(trim(parts[0]));
  int distance = int(trim(parts[1]));
  if (angle < 0 || angle > 180) return;

  // Work out which way the servo is moving, so the trail follows behind it
  if (angle > currentAngle) sweepDirection = 1;
  if (angle < currentAngle) sweepDirection = -1;

  currentAngle = angle;
  currentDistance = distance;
  distances[angle] = distance;  // Overwrites what we saw here on the last sweep
  seenAtMs[angle] = millis();
}

void draw() {
  background(0, 15, 0);
  drawGrid();
  drawSweepTrail();
  drawObjects();
  drawSweepLine();
  drawTitleBar();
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

// Four range rings (every MAX_CM/4 cm) and angle lines every 30 degrees
void drawGrid() {
  stroke(0, 140, 0);
  strokeWeight(1.5);
  noFill();
  textSize(14);

  int ringStep = MAX_CM / 4;
  for (int cm = ringStep; cm <= MAX_CM; cm += ringStep) {
    float d = 2 * cm * radius / MAX_CM;
    arc(centerX, centerY, d, d, PI, TWO_PI);

    fill(0, 200, 0);
    text(cm + " cm", toScreenX(0, cm) - 40, centerY + 20);
    noFill();
  }

  for (int angle = 0; angle <= 180; angle += 30) {
    line(centerX, centerY, toScreenX(angle, MAX_CM), toScreenY(angle, MAX_CM));

    fill(0, 200, 0);
    textAlign(CENTER, CENTER);
    text(angle + "°", toScreenX(angle, MAX_CM + 6), toScreenY(angle, MAX_CM + 6));
    textAlign(LEFT, BASELINE);
    noFill();
  }
}

// A mark for every angle where something was detected within range.
// Yellow = in range but safe (LED green), red = closer than WARN_CM (LED red).
// New marks are bright and slowly dim, like an old radar screen.
void drawObjects() {
  strokeWeight(8);
  for (int angle = 0; angle <= 180; angle++) {
    int cm = distances[angle];
    if (cm >= 1 && cm <= MAX_CM && hasNeighbor(angle)) {
      int ageMs = millis() - seenAtMs[angle];
      float glow = constrain(map(ageMs, 0, FADE_MS, 255, MIN_GLOW), MIN_GLOW, 255);
      if (glow <= 0) continue;
      if (cm < WARN_CM) stroke(255, 40, 40, glow);   // close: red, same as the LED
      else              stroke(255, 200, 0, glow);   // far: yellow
      point(toScreenX(angle, cm), toScreenY(angle, cm));
    }
  }
}

// True if the angle next to this one saw something at about the same distance.
// Real objects are wider than 1 degree, so a dot with no neighbor is usually a stray echo.
boolean hasNeighbor(int angle) {
  int cm = distances[angle];
  for (int n = angle - 1; n <= angle + 1; n += 2) {
    if (n < 0 || n > 180) continue;
    if (distances[n] >= 1 && abs(distances[n] - cm) <= NEIGHBOR_CM) return true;
  }
  return false;
}

// Fading green wedge behind the sweep line (the "afterglow").
// Each 1-degree slice is drawn a little more transparent than the one before it.
void drawSweepTrail() {
  noStroke();
  for (int i = 0; i < TRAIL_DEG; i++) {
    int a1 = currentAngle - sweepDirection * i;
    int a2 = a1 - sweepDirection;
    if (a2 < 0 || a2 > 180) break;  // Stop at the edge of the radar

    fill(80, 255, 80, map(i, 0, TRAIL_DEG, 110, 0));
    triangle(centerX, centerY,
             toScreenX(a1, MAX_CM), toScreenY(a1, MAX_CM),
             toScreenX(a2, MAX_CM), toScreenY(a2, MAX_CM));
  }
}

// Bright line showing where the sensor is pointing right now
void drawSweepLine() {
  stroke(80, 255, 80);
  strokeWeight(3);
  line(centerX, centerY, toScreenX(currentAngle, MAX_CM), toScreenY(currentAngle, MAX_CM));
}

// Text at the bottom: angle, distance and warning
void drawInfoPanel() {
  noStroke();
  fill(0);
  rect(0, height - 80, width, 80);

  textSize(24);
  fill(0, 220, 0);
  text("Angle: " + currentAngle + "°", 60, height - 32);

  if (currentDistance >= 1 && currentDistance <= MAX_CM) {
    text("Distance: " + currentDistance + " cm", 300, height - 32);
  } else {
    text("Distance: out of range", 300, height - 32);
  }

  if (currentDistance >= 1 && currentDistance < WARN_CM) {
    fill(255, 40, 40);
    text("OBJECT CLOSE", 700, height - 32);
  }

  if (port == null) {
    fill(255, 40, 40);
    text("NO ARDUINO FOUND - plug it in and restart", 700, height - 32);
  }
}

// Bar across the top: project name on the left, team on the right
void drawTitleBar() {
  noStroke();
  fill(0);
  rect(0, 0, width, TITLE_BAR_H);
  stroke(0, 140, 0);
  strokeWeight(1);
  line(0, TITLE_BAR_H, width, TITLE_BAR_H);

  fill(80, 255, 80);
  textSize(30);
  textAlign(LEFT, CENTER);
  text("SPARTAN ECHO", 30, TITLE_BAR_H / 2 - 2);

  fill(0, 180, 0);
  textSize(16);
  text("Ultrasonic Radar  |  Tech 60  |  SJSU", 270, TITLE_BAR_H / 2);

  textAlign(RIGHT, CENTER);
  text("Subir Khan & Dhiryen Moorthi", width - 30, TITLE_BAR_H / 2);
  textAlign(LEFT, BASELINE);
}
