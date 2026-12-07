/*
  Spartan Echo - Radar Display (Processing side)
  Tech 60, SJSU - Subir Khan & Dhiryen Moorthi

  Reads "angle,distance." messages from the Arduino over USB
  and draws a live radar screen.

  Controls (sent to the Arduino as "S" or "A<angle>"):
    SWEEP / 0° ... 180° buttons   sweep back and forth, or hold the sensor at that angle
    Click on the radar            point the sensor where you clicked
    Left / right arrow keys       turn the sensor 5 degrees
    S key                         back to sweeping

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
final int WARN_CM = 30;   // Closer than this = "OBJECT CLOSE" (same as the Arduino's red LED)

// ----- Look -----
final int TRAIL_DEG   = 25;    // Degrees of fading green trail behind the sweep line
final int FADE_MS     = 6000;  // How long an object takes to fade out completely
final int NEIGHBOR_CM = 5;     // An object only shows if the next angle saw something within this many cm (hides stray echoes)
final int TITLE_BAR_H = 64;
final int MODE_BAR_H  = 48;
final int INFO_BAR_H  = 80;

// ----- Sensor control -----
final String[] MODE_LABELS = {"SWEEP", "0°", "30°", "60°", "90°", "120°", "150°", "180°"};
final int[]    MODE_VALUES = {-1, 0, 30, 60, 90, 120, 150, 180};  // -1 = sweep
final int      NUDGE_DEG   = 5;  // How far one arrow-key press turns the sensor

// ----- Colors -----
final color BG         = color(4, 12, 6);
final color GRID       = color(0, 110, 40);
final color GRID_TEXT  = color(0, 170, 60);
final color SWEEP      = color(80, 255, 120);
final color FAR_COLOR  = color(255, 200, 0);    // Object in range but safe (LED green)
final color NEAR_COLOR = color(255, 50, 50);    // Object closer than WARN_CM (LED red)

Serial port;

int currentAngle = 0;
int currentDistance = 0;
int sweepDirection = 1;          // 1 = sweeping toward 180, -1 = sweeping back toward 0
int[] distances = new int[181];  // Last distance seen at each angle (0 = nothing)
int[] seenAtMs  = new int[181];  // When each angle was last measured (for fading)
int selectedMode = -1;           // -1 = sweeping, 0..180 = sensor held at that angle

// Radar geometry (set in setup)
float centerX, centerY;  // Center of the radar (bottom middle)
float radius;            // Radius in pixels of the MAX_CM ring

void setup() {
  size(1200, 808);
  smooth(8);

  centerX = width / 2;
  centerY = height - INFO_BAR_H - 50;
  radius  = 520;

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
  background(BG);
  drawWarningZone();
  drawGrid();
  drawSweepTrail();
  drawObjects();
  drawSweepLine();
  drawHeldBlip();
  drawTitleBar();
  drawModeBar();
  drawInfoBar();
}

// ----- Sensor control -----

// Tells the Arduino to sweep (-1) or to hold the sensor at one angle (0..180)
void setMode(int angle) {
  selectedMode = angle;
  if (port != null) {
    port.write(angle < 0 ? "S\n" : "A" + angle + "\n");
  }
}

// Where each button sits in the mode bar
float buttonX(int i) { return i == 0 ? 120 : 218 + (i - 1) * 70; }
float buttonW(int i) { return i == 0 ? 90 : 62; }
final float BUTTON_Y = TITLE_BAR_H + 8;
final float BUTTON_H = MODE_BAR_H - 16;

boolean overButton(int i) {
  return mouseX >= buttonX(i) && mouseX <= buttonX(i) + buttonW(i)
      && mouseY >= BUTTON_Y && mouseY <= BUTTON_Y + BUTTON_H;
}

void mousePressed() {
  for (int i = 0; i < MODE_LABELS.length; i++) {
    if (overButton(i)) {
      setMode(MODE_VALUES[i]);
      return;
    }
  }
  // Click on the radar: point the sensor at that spot
  if (mouseY <= centerY + 10 && dist(mouseX, mouseY, centerX, centerY) <= radius + 30) {
    int angle = round(degrees(atan2(centerY - mouseY, mouseX - centerX)));
    setMode(constrain(angle, 0, 180));
  }
}

void keyPressed() {
  if (key == 's' || key == 'S') {
    setMode(-1);
  } else if (key == CODED && (keyCode == LEFT || keyCode == RIGHT)) {
    int from = selectedMode >= 0 ? selectedMode : currentAngle;
    int step = (keyCode == LEFT) ? NUDGE_DEG : -NUDGE_DEG;  // 180° is on the left of the screen
    setMode(constrain(from + step, 0, 180));
  }
}

// Converts a radar position (angle in degrees, distance in cm) to screen x/y.
// 0 degrees points right, 90 points straight up, 180 points left.
float toScreenX(float angle, float cm) {
  return centerX + cos(radians(angle)) * cm * radius / MAX_CM;
}
float toScreenY(float angle, float cm) {
  return centerY - sin(radians(angle)) * cm * radius / MAX_CM;
}

boolean inRange(int cm) {
  return cm >= 1 && cm <= MAX_CM;
}

// Faint red half-circle showing the "too close" zone (inside WARN_CM).
// It glows brighter while the sensor is looking at something inside it.
void drawWarningZone() {
  boolean alert = currentDistance >= 1 && currentDistance < WARN_CM;
  float d = 2 * WARN_CM * radius / MAX_CM;
  noStroke();
  fill(255, 40, 40, alert ? 45 : 14);
  arc(centerX, centerY, d, d, PI, TWO_PI, PIE);
}

// Four range rings (every MAX_CM/4 cm) and angle lines every 30 degrees
void drawGrid() {
  noFill();
  textSize(14);

  int ringStep = MAX_CM / 4;
  for (int cm = ringStep; cm <= MAX_CM; cm += ringStep) {
    float d = 2 * cm * radius / MAX_CM;
    stroke(cm == WARN_CM ? color(200, 50, 50) : GRID);  // The warning ring is red
    strokeWeight(cm == MAX_CM ? 2 : 1);
    arc(centerX, centerY, d, d, PI, TWO_PI);

    noStroke();
    fill(cm == WARN_CM ? color(230, 80, 80) : GRID_TEXT);
    textAlign(CENTER, TOP);
    text(cm + " cm", toScreenX(0, cm), centerY + 8);
    noFill();
  }

  stroke(GRID);
  strokeWeight(1);
  for (int angle = 0; angle <= 180; angle += 30) {
    line(centerX, centerY, toScreenX(angle, MAX_CM), toScreenY(angle, MAX_CM));

    noStroke();
    fill(GRID_TEXT);
    textAlign(CENTER, CENTER);
    text(angle + "°", toScreenX(angle, MAX_CM + 4), toScreenY(angle, MAX_CM + 4));
    stroke(GRID);
  }
  textAlign(LEFT, BASELINE);
}

// True if the angle next to this one saw something at about the same distance.
// Real objects are wider than 1 degree, so a reading with no neighbor is usually a stray echo.
boolean hasNeighbor(int angle) {
  int cm = distances[angle];
  for (int n = angle - 1; n <= angle + 1; n += 2) {
    if (n < 0 || n > 180) continue;
    if (inRange(distances[n]) && abs(distances[n] - cm) <= NEIGHBOR_CM) return true;
  }
  return false;
}

// Should the reading at this angle be drawn? While the sensor is held still, only one angle
// gets new readings, so that angle is always shown even without a neighbor.
boolean passesFilter(int angle) {
  return hasNeighbor(angle) || (selectedMode >= 0 && angle == currentAngle);
}

// Average of this reading and nearby readings from the same object (2 degrees each side).
// The sensor jitters by a few cm, so this turns a zig-zag into a smooth outline.
float smoothedCm(int angle) {
  int cm = distances[angle];
  float sum = 0;
  int count = 0;
  for (int n = angle - 2; n <= angle + 2; n++) {
    if (n < 0 || n > 180) continue;
    if (inRange(distances[n]) && abs(distances[n] - cm) <= NEIGHBOR_CM) {
      sum += distances[n];
      count++;
    }
  }
  return sum / count;
}

// 255 when just seen, fading to 0 after FADE_MS
float glowAt(int angle) {
  return constrain(map(millis() - seenAtMs[angle], 0, FADE_MS, 255, 0), 0, 255);
}

// Objects are drawn as solid outlines: neighboring readings at about the same
// distance are joined with a line, so a hand or a can shows as one clean shape
// instead of a cloud of dots. Yellow = in range, red = closer than WARN_CM.
void drawObjects() {
  strokeCap(ROUND);
  for (int angle = 0; angle <= 180; angle++) {
    int cm = distances[angle];
    if (!inRange(cm) || !passesFilter(angle)) continue;
    float glow = glowAt(angle);
    if (glow <= 0) continue;

    color c = cm < WARN_CM ? NEAR_COLOR : FAR_COLOR;
    float x = toScreenX(angle, smoothedCm(angle));
    float y = toScreenY(angle, smoothedCm(angle));

    // Soft glow under the line
    stroke(c, glow * 0.25);
    strokeWeight(16);
    point(x, y);

    // Join to the next angle if it is part of the same object
    int next = angle + 1;
    stroke(c, glow);
    strokeWeight(6);
    if (next <= 180 && inRange(distances[next]) && abs(distances[next] - cm) <= NEIGHBOR_CM) {
      line(x, y, toScreenX(next, smoothedCm(next)), toScreenY(next, smoothedCm(next)));
    } else {
      point(x, y);
    }
  }
}

// Fading green wedge behind the sweep line (the "afterglow").
// Each 1-degree slice is drawn a little more transparent than the one before it.
void drawSweepTrail() {
  if (selectedMode >= 0) return;  // No trail while the sensor is held at one angle
  noStroke();
  for (int i = 0; i < TRAIL_DEG; i++) {
    int a1 = currentAngle - sweepDirection * i;
    int a2 = a1 - sweepDirection;
    if (a2 < 0 || a2 > 180) break;  // Stop at the edge of the radar

    fill(SWEEP, map(i, 0, TRAIL_DEG, 70, 0));
    triangle(centerX, centerY,
             toScreenX(a1, MAX_CM), toScreenY(a1, MAX_CM),
             toScreenX(a2, MAX_CM), toScreenY(a2, MAX_CM));
  }
}

// Bright line showing where the sensor is pointing right now
void drawSweepLine() {
  stroke(SWEEP);
  strokeWeight(3);
  line(centerX, centerY, toScreenX(currentAngle, MAX_CM), toScreenY(currentAngle, MAX_CM));
  noStroke();
  fill(SWEEP);
  ellipse(centerX, centerY, 12, 12);
}

// While the sensor is held at one angle, the object it sees is a single reading, which would be
// a tiny dot under the sweep line. Draw it as a short arc across the sensor's beam instead.
void drawHeldBlip() {
  if (selectedMode < 0 || !inRange(currentDistance)) return;
  color c = currentDistance < WARN_CM ? NEAR_COLOR : FAR_COLOR;
  float d = 2 * currentDistance * radius / MAX_CM;
  noFill();
  strokeCap(ROUND);
  stroke(c, 70);
  strokeWeight(18);
  arc(centerX, centerY, d, d, radians(-currentAngle - 6), radians(-currentAngle + 6));
  stroke(c);
  strokeWeight(6);
  arc(centerX, centerY, d, d, radians(-currentAngle - 6), radians(-currentAngle + 6));
}

// Bar across the top: project name on the left, team on the right
void drawTitleBar() {
  noStroke();
  fill(0);
  rect(0, 0, width, TITLE_BAR_H);
  stroke(GRID);
  strokeWeight(1);
  line(0, TITLE_BAR_H, width, TITLE_BAR_H);

  fill(SWEEP);
  textSize(30);
  textAlign(LEFT, CENTER);
  text("SPARTAN ECHO", 30, TITLE_BAR_H / 2 - 2);

  fill(GRID_TEXT);
  textSize(16);
  text("Ultrasonic Radar  |  Tech 60  |  SJSU", 270, TITLE_BAR_H / 2);

  textAlign(RIGHT, CENTER);
  text("Subir Khan & Dhiryen Moorthi", width - 30, TITLE_BAR_H / 2);
  textAlign(LEFT, BASELINE);
}

// Strip under the title bar: SWEEP and fixed-angle buttons, plus a hint for the other controls
void drawModeBar() {
  float top = TITLE_BAR_H;
  noStroke();
  fill(0);
  rect(0, top + 1, width, MODE_BAR_H - 1);
  stroke(GRID);
  strokeWeight(1);
  line(0, top + MODE_BAR_H, width, top + MODE_BAR_H);

  float mid = top + MODE_BAR_H / 2;
  noStroke();
  fill(GRID_TEXT);
  textSize(14);
  textAlign(LEFT, CENTER);
  text("SENSOR", 30, mid);

  textAlign(CENTER, CENTER);
  for (int i = 0; i < MODE_LABELS.length; i++) {
    boolean selected = (selectedMode == MODE_VALUES[i]);
    strokeWeight(1);
    stroke(selected || overButton(i) ? SWEEP : GRID);
    fill(selected ? SWEEP : color(0));
    rect(buttonX(i), BUTTON_Y, buttonW(i), BUTTON_H, 6);
    fill(selected ? BG : (overButton(i) ? SWEEP : GRID_TEXT));
    text(MODE_LABELS[i], buttonX(i) + buttonW(i) / 2, mid - 1);
  }

  noStroke();
  fill(GRID_TEXT);
  textAlign(RIGHT, CENTER);
  text("Click the radar to aim    ← →  turn 5°    S  sweep", width - 30, mid);
  textAlign(LEFT, BASELINE);
}

// Bar across the bottom: angle, distance, nearest object and a CLEAR / OBJECT CLOSE badge
void drawInfoBar() {
  float top = height - INFO_BAR_H;
  noStroke();
  fill(0);
  rect(0, top, width, INFO_BAR_H);
  stroke(GRID);
  strokeWeight(1);
  line(0, top, width, top);

  float mid = top + INFO_BAR_H / 2;
  textAlign(LEFT, CENTER);
  textSize(14);
  fill(GRID_TEXT);
  text(selectedMode < 0 ? "ANGLE (SWEEP)" : "ANGLE (HELD)", 40, mid - 16);
  text("DISTANCE", 200, mid - 16);
  text("NEAREST OBJECT", 420, mid - 16);

  textSize(26);
  fill(SWEEP);
  text(currentAngle + "°", 40, mid + 12);
  text(inRange(currentDistance) ? currentDistance + " cm" : "--", 200, mid + 12);

  // Nearest object still on screen
  int nearestAngle = -1;
  for (int a = 0; a <= 180; a++) {
    if (inRange(distances[a]) && passesFilter(a) && glowAt(a) > 0) {
      if (nearestAngle < 0 || distances[a] < distances[nearestAngle]) nearestAngle = a;
    }
  }
  text(nearestAngle < 0 ? "none" : distances[nearestAngle] + " cm at " + nearestAngle + "°", 420, mid + 12);

  // Status badge
  String status;
  color badge;
  if (port == null) {
    status = "NO ARDUINO - PLUG IN AND RESTART";
    badge = color(120);
  } else if (currentDistance >= 1 && currentDistance < WARN_CM) {
    status = "OBJECT CLOSE";
    badge = NEAR_COLOR;
  } else {
    status = "CLEAR";
    badge = color(0, 170, 70);
  }
  textSize(20);
  float w = textWidth(status) + 40;
  fill(badge);
  rect(width - 40 - w, mid - 20, w, 40, 8);
  fill(255);
  textAlign(CENTER, CENTER);
  text(status, width - 40 - w / 2, mid - 2);
  textAlign(LEFT, BASELINE);
}
