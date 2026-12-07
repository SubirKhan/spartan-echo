/*
  Spartan Echo - Radar Display (Processing side)
  Tech 60, SJSU - Subir Khan & Dhiryen Moorthi

  Reads "angle,distance." messages from the Arduino over USB
  and draws a live radar screen.

  Buttons (some send a command line to the Arduino, shown in quotes):
    SENSOR  SWEEP / 0° ... 180°    sweep back and forth, or hold the sensor at one angle  ("S", "A90")
    BEAM    ON / OFF               show the sensor's sound beam (a cone about 30° wide)
    SPEED   SLOW / NORMAL / FAST   how fast the sensor sweeps                              ("T9000", "T6000", "T3500")
    RANGE                          how far out the radar screen reaches
    UNITS   CM / IN                centimeters or inches
    BUZZER  ON / OFF               turn the Arduino's buzzer on or off (LEDs still work)  ("B1", "B0")

  Mouse and keys:
    Click on the radar      point the sensor where you clicked
    Left / right arrows     turn the sensor 5 degrees
    S                       back to sweeping
    F                       full screen on / off (Esc also leaves full screen)
    P                       save a screenshot to the Desktop

  If the USB cable comes out, the badge says NO SIGNAL and the display reconnects by itself
  when it is plugged back in (and sends the Arduino the current settings again).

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
final int   WARN_CM   = 30;    // Closer than this = "OBJECT CLOSE" (same as the Arduino's red LED)
final float CM_PER_IN = 2.54;
final int[] RANGE_CM  = {40, 60, 100};   // RANGE buttons in centimeter mode
final int[] RANGE_IN  = {16, 24, 40};    // RANGE buttons in inch mode (about the same sizes)
final String[] SPEED_NAMES = {"SLOW", "NORMAL", "FAST"};
final int[]    SPEED_MS    = {9000, 6000, 3500};  // Time for one sweep (0 -> 180) at each speed

// ----- Look -----
final int TRAIL_DEG    = 25;    // Degrees of fading green trail behind the sweep line
final int FADE_MS      = 6000;  // How long an object takes to fade out completely
final int NEIGHBOR_CM  = 5;     // Readings this close in distance belong to the same object...
final int NEIGHBOR_DEG = 3;     // ...if they are at most this many degrees apart. A reading with no
                                // neighbor is hidden (it is usually a stray echo).
final int NUDGE_DEG    = 5;     // How far one arrow-key press turns the sensor
final int BEAM_HALF_DEG = 15;   // The sensor's sound spreads out about 15° to each side of where it points

// ----- Connection -----
final int NO_SIGNAL_MS = 1500;  // Show "NO SIGNAL" after this long without a message
final int LOST_MS      = 3000;  // After this long, close the port and look for the Arduino again
final int RETRY_MS     = 2000;  // How often to look for the Arduino while it is unplugged

// ----- Layout -----
// Everything is drawn on a PAGE_W x PAGE_H "page" that is scaled to fit the window,
// so full screen (or a bigger window) just makes everything bigger.
final int PAGE_W = 1200;
final int PAGE_H = 856;
final int TITLE_BAR_H     = 64;
final int CONTROL_ROW_H   = 48;   // Two rows of buttons under the title bar
final int CONTROLS_BOTTOM = TITLE_BAR_H + 2 * CONTROL_ROW_H;
final int INFO_BAR_H      = 80;
final int BUTTON_H        = 32;

// ----- Colors -----
final color BG         = color(4, 12, 6);
final color GRID       = color(0, 110, 40);
final color GRID_TEXT  = color(0, 170, 60);
final color SWEEP      = color(80, 255, 120);
final color FAR_COLOR  = color(255, 200, 0);    // Object in range but safe (LED green)
final color NEAR_COLOR = color(255, 50, 50);    // Object closer than WARN_CM (LED red)
final color WARN_RING  = color(200, 50, 50);
final color WARN_TEXT  = color(230, 80, 80);

Serial port;
int portOpenedMs = 0;
int lastMessageMs = -1;          // When the last message arrived from the Arduino
int lastRetryMs = 0;             // When we last looked for the Arduino
boolean sentSettings = false;    // Have we told the Arduino the current settings since it restarted?
int nearestAngle = -1;           // Angle of the nearest object on screen (-1 = none)

int currentAngle = 0;
int currentDistance = 0;
int sweepDirection = 1;          // 1 = sweeping toward 180, -1 = sweeping back toward 0
int[] distances = new int[181];  // Last distance seen at each angle (0 = nothing)
int[] seenAtMs  = new int[181];  // When each angle was last measured (for fading)

// ----- Settings picked with the buttons -----
int selectedMode  = -1;      // -1 = sweeping, 0..180 = sensor held at that angle
int speedIndex    = 1;       // NORMAL
int rangeIndex    = 1;       // 60 cm / 24 in
boolean useInches = false;
boolean buzzerOn  = true;
boolean isFullScreen = false;
boolean showBeam  = true;

// Radar geometry (on the page)
final float centerX = PAGE_W / 2;                  // Center of the radar (bottom middle)
final float centerY = PAGE_H - INFO_BAR_H - 50;
final float radius  = 520;                         // Radius in pixels of the outer ring
float rangeCm;                                     // Distance of the outer ring, in cm

// Where the page sits in the window (set every frame)
float pageScale = 1, pageX = 0, pageY = 0;

float alertPhase = 0;            // Drives the pulsing of the "too close" warning
int lastFrameMs = 0;
int savedMessageUntil = 0;       // Show "Screenshot saved" until this time
String savedFile = "";

ArrayList<UiButton> buttons = new ArrayList<UiButton>();

void setup() {
  size(1200, 856);
  smooth(8);
  surface.setTitle("Spartan Echo");
  surface.setResizable(true);
  makeButtons();

  println("Available serial ports:");
  printArray(Serial.list());

  String portName = findArduinoPort();
  if (portName == null) {
    println("No Arduino found yet. Plug it in - the display connects by itself.");
    return;
  }
  openPort(portName);
}

// Finds a port that looks like a USB Arduino. On a Mac, the "/dev/cu." version is the one to use.
String findUsbPort() {
  String[] ports = Serial.list();
  for (String p : ports) {
    if (p.startsWith("/dev/cu.") && (p.contains("usbserial") || p.contains("usbmodem"))) return p;
  }
  for (String p : ports) {
    if (p.contains("usbserial") || p.contains("usbmodem") || p.contains("ttyUSB") || p.contains("ttyACM")) return p;
  }
  return null;
}

// Picks the Arduino's USB port so nobody has to set PORT_INDEX by hand.
// If none looks like an Arduino (e.g. on Windows), it falls back to PORT_INDEX.
String findArduinoPort() {
  String usb = findUsbPort();
  if (usb != null) return usb;
  String[] ports = Serial.list();
  if (PORT_INDEX < ports.length) return ports[PORT_INDEX];
  return null;
}

void openPort(String portName) {
  if (portName == null) return;
  println("Using port: " + portName);
  try {
    port = new Serial(this, portName, BAUD_RATE);
    port.bufferUntil('.');  // Call serialEvent() each time a full message arrives
    portOpenedMs = millis();
    sentSettings = false;   // The Arduino restarts when the port opens: send it the settings again
  } catch (Exception e) {
    println("Could not open " + portName + " (" + e.getMessage() + ")");
    port = null;
  }
}

// Called every frame. If the Arduino goes quiet (USB cable pulled out), close the port and
// keep looking for it, so plugging it back in reconnects by itself.
void checkConnection() {
  int now = millis();
  if (port != null) {
    int heardMs = max(lastMessageMs, portOpenedMs + 2500);  // Give it 2.5 s to restart after opening
    if (now - heardMs > LOST_MS) {
      println("Lost the Arduino - waiting for it to be plugged back in");
      try {
        port.stop();
      } catch (Exception e) {
        // The port may already be gone; that's fine
      }
      port = null;
      lastRetryMs = now;
    }
  } else if (now - lastRetryMs > RETRY_MS) {
    lastRetryMs = now;
    openPort(findUsbPort());
  }
}

// Is the Arduino sending messages right now?
boolean receiving() {
  return lastMessageMs >= portOpenedMs && millis() - lastMessageMs < NO_SIGNAL_MS;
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

  // The Arduino restarts when the port opens. Once it is running again,
  // send it the current settings in case a button was pressed while it was starting up.
  if (!sentSettings && millis() - portOpenedMs > 2500) {
    sentSettings = true;
    sendSettings();
  }

  // Work out which way the servo is moving, so the trail follows behind it
  if (angle > currentAngle) sweepDirection = 1;
  if (angle < currentAngle) sweepDirection = -1;

  currentAngle = angle;
  currentDistance = distance;
  distances[angle] = distance;  // Overwrites what we saw here on the last sweep
  seenAtMs[angle] = millis();
  lastMessageMs = millis();
}

void draw() {
  checkConnection();
  restoreWindowIfDue();
  rangeCm = useInches ? RANGE_IN[rangeIndex] * CM_PER_IN : RANGE_CM[rangeIndex];
  int now = millis();
  if (isAlert()) alertPhase += TWO_PI * (now - lastFrameMs) / alertPeriodMs();
  lastFrameMs = now;

  // Fit the page into the window, centered (black bars fill any leftover space)
  pageScale = min(width / (float) PAGE_W, height / (float) PAGE_H);
  pageX = (width - PAGE_W * pageScale) / 2;
  pageY = (height - PAGE_H * pageScale) / 2;
  background(0);
  pushMatrix();
  translate(pageX, pageY);
  scale(pageScale);

  noStroke();
  fill(BG);
  rect(0, 0, PAGE_W, PAGE_H);
  drawWarningZone();
  drawGrid();
  drawSweepTrail();
  drawBeam();
  findNearest();
  drawObjects();
  drawSweepLine();
  drawHeldBlip();
  drawNearestMarker();
  drawAlertGlow();
  drawTitleBar();
  drawControls();
  drawInfoBar();
  drawSavedMessage();
  popMatrix();
}

// ----- Units and helpers -----

// Converts a radar position (angle in degrees, distance in cm) to page x/y.
// 0 degrees points right, 90 points straight up, 180 points left.
float toScreenX(float angle, float cm) {
  return centerX + cos(radians(angle)) * cm * radius / rangeCm;
}
float toScreenY(float angle, float cm) {
  return centerY - sin(radians(angle)) * cm * radius / rangeCm;
}

boolean inRange(int cm) {
  return cm >= 1 && cm <= rangeCm;
}

// "23 cm" or "9.1 in"
String distanceText(float cm) {
  if (useInches) return nf(cm / CM_PER_IN, 0, 1) + " in";
  return round(cm) + " cm";
}

// The mouse position on the page (the page may be scaled and moved to fit the window)
float pageMouseX() { return (mouseX - pageX) / pageScale; }
float pageMouseY() { return (mouseY - pageY) / pageScale; }

// ----- Sending commands to the Arduino -----

void send(String command) {
  if (port != null) port.write(command + "\n");
}

void setMode(int angle) {     // -1 = sweep, 0..180 = hold the sensor at that angle
  selectedMode = angle;
  send(angle < 0 ? "S" : "A" + angle);
}

void setSpeed(int index) {
  speedIndex = index;
  send("T" + SPEED_MS[index]);
}

void setBuzzer(boolean on) {
  buzzerOn = on;
  send(on ? "B1" : "B0");
}

void sendSettings() {
  send("T" + SPEED_MS[speedIndex]);
  send(buzzerOn ? "B1" : "B0");
  send(selectedMode < 0 ? "S" : "A" + selectedMode);
}

// ----- Mouse and keys -----

void mousePressed() {
  for (UiButton b : buttons) {
    if (b.isMouseOver()) {
      b.press();
      return;
    }
  }
  // Click on the radar: point the sensor at that spot
  float mx = pageMouseX(), my = pageMouseY();
  if (my <= centerY + 10 && dist(mx, my, centerX, centerY) <= radius + 30) {
    int angle = round(degrees(atan2(centerY - my, mx - centerX)));
    setMode(constrain(angle, 0, 180));
  }
}

void keyPressed() {
  if (key == ESC) {
    key = 0;  // Esc leaves full screen instead of quitting the app
    if (isFullScreen) toggleFullScreen();
  } else if (key == 's' || key == 'S') {
    setMode(-1);
  } else if (key == 'f' || key == 'F') {
    toggleFullScreen();
  } else if (key == 'p' || key == 'P') {
    saveScreenshot();
  } else if (key == CODED && (keyCode == LEFT || keyCode == RIGHT)) {
    int from = selectedMode >= 0 ? selectedMode : currentAngle;
    int step = (keyCode == LEFT) ? NUDGE_DEG : -NUDGE_DEG;  // 180° is on the left of the screen
    setMode(constrain(from + step, 0, 180));
  }
}

// Full screen on the screen the window is on. The page scales up to fill it.
int windowW, windowH, windowX, windowY;  // The window's size and position before going full screen
int restoreWindowAtMs = -1;              // When to put the window back after leaving full screen

void toggleFullScreen() {
  isFullScreen = !isFullScreen;
  final boolean goFull = isFullScreen;
  final java.awt.Frame frame = ((processing.awt.PSurfaceAWT.SmoothCanvas) surface.getNative()).getFrame();
  if (goFull) {
    windowW = width;
    windowH = height;
    windowX = frame.getX();
    windowY = frame.getY();
  }
  java.awt.EventQueue.invokeLater(new Runnable() {
    public void run() {
      frame.getGraphicsConfiguration().getDevice().setFullScreenWindow(goFull ? frame : null);
    }
  });
  // macOS finishes leaving full screen on its own time, so put the old size back a moment later
  if (!goFull) restoreWindowAtMs = millis() + 500;
}

// Called every frame: puts the window back to its old size after leaving full screen
void restoreWindowIfDue() {
  if (restoreWindowAtMs < 0 || millis() < restoreWindowAtMs) return;
  restoreWindowAtMs = -1;
  surface.setSize(windowW, windowH);
  surface.setLocation(windowX, windowY);
}

// Saves what is on screen right now as a PNG on the Desktop (handy for the report)
void saveScreenshot() {
  savedFile = "spartan-echo-" + year() + nf(month(), 2) + nf(day(), 2) + "-"
            + nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2) + ".png";
  save(System.getProperty("user.home") + "/Desktop/" + savedFile);
  savedMessageUntil = millis() + 2500;
}

// ----- Buttons -----

void makeButtons() {
  float row1 = TITLE_BAR_H + (CONTROL_ROW_H - BUTTON_H) / 2;
  float row2 = row1 + CONTROL_ROW_H;

  buttons.add(new UiButton("sensor", -1, 100, row1, 84));
  for (int i = 0; i <= 6; i++) {
    buttons.add(new UiButton("sensor", i * 30, 192 + i * 62, row1, 56));
  }
  buttons.add(new UiButton("beam", 1, 702, row1, 50));
  buttons.add(new UiButton("beam", 0, 758, row1, 54));
  float x = 928;
  for (int i = 0; i < SPEED_MS.length; i++) {
    float w = (i == 1) ? 86 : 70;
    buttons.add(new UiButton("speed", i, x, row1, w));
    x += w + 8;
  }

  for (int i = 0; i < RANGE_CM.length; i++) {
    buttons.add(new UiButton("range", i, 100 + i * 80, row2, 72));
  }
  buttons.add(new UiButton("units", 0, 420, row2, 46));
  buttons.add(new UiButton("units", 1, 474, row2, 46));
  buttons.add(new UiButton("buzzer", 1, 616, row2, 50));
  buttons.add(new UiButton("buzzer", 0, 674, row2, 54));
}

class UiButton {
  String group;   // "sensor", "beam", "speed", "range", "units" or "buzzer"
  int value;      // What this button picks (an angle, or an index into a list, or 0/1)
  float x, y, w;

  UiButton(String group, int value, float x, float y, float w) {
    this.group = group;
    this.value = value;
    this.x = x;
    this.y = y;
    this.w = w;
  }

  boolean isMouseOver() {
    float mx = pageMouseX(), my = pageMouseY();
    return mx >= x && mx <= x + w && my >= y && my <= y + BUTTON_H;
  }

  String label() {
    if (group.equals("sensor")) return value < 0 ? "SWEEP" : value + "°";
    if (group.equals("speed"))  return SPEED_NAMES[value];
    if (group.equals("range"))  return useInches ? RANGE_IN[value] + " in" : RANGE_CM[value] + " cm";
    if (group.equals("units"))  return value == 1 ? "IN" : "CM";
    return value == 1 ? "ON" : "OFF";
  }

  boolean isSelected() {
    if (group.equals("sensor")) return selectedMode == value;
    if (group.equals("speed"))  return speedIndex == value;
    if (group.equals("range"))  return rangeIndex == value;
    if (group.equals("units"))  return useInches == (value == 1);
    if (group.equals("beam"))   return showBeam == (value == 1);
    return buzzerOn == (value == 1);
  }

  void press() {
    if (group.equals("sensor"))     setMode(value);
    else if (group.equals("beam"))  showBeam = (value == 1);
    else if (group.equals("speed")) setSpeed(value);
    else if (group.equals("range")) rangeIndex = value;
    else if (group.equals("units")) useInches = (value == 1);
    else                            setBuzzer(value == 1);
  }
}

// ----- "Too close" warning -----

boolean isAlert() {
  return receiving() && currentDistance >= 1 && currentDistance < WARN_CM;
}

// The warning pulses faster as the object gets closer (like the buzzer): 300 ms at 10 cm, 900 ms at 30 cm
float alertPeriodMs() {
  return map(constrain(currentDistance, 10, WARN_CM), 10, WARN_CM, 300, 900);
}

// 0 -> 1 -> 0 while the warning is on
float pulse() {
  return 0.5 + 0.5 * sin(alertPhase);
}

// Faint red half-circle showing the "too close" zone (inside WARN_CM).
// It pulses while the sensor is looking at something inside it.
void drawWarningZone() {
  float d = 2 * WARN_CM * radius / rangeCm;
  noStroke();
  fill(255, 40, 40, isAlert() ? 25 + 45 * pulse() : 14);
  arc(centerX, centerY, d, d, PI, TWO_PI, PIE);
}

// Red glow around the edges of the radar while something is too close
void drawAlertGlow() {
  if (!isAlert()) return;
  float top = CONTROLS_BOTTOM;
  float h = PAGE_H - INFO_BAR_H - top;
  float strength = 50 + 110 * pulse();
  noFill();
  strokeWeight(3);
  for (int i = 0; i < 16; i++) {
    stroke(NEAR_COLOR, strength * (1 - i / 16.0));
    rect(1.5 + i * 3, top + 1.5 + i * 3, PAGE_W - 3 - i * 6, h - 3 - i * 6);
  }
}

// ----- Radar -----

// Four range rings and angle lines every 30 degrees.
// The red ring is the warning distance (WARN_CM).
void drawGrid() {
  textSize(14);
  int top  = useInches ? RANGE_IN[rangeIndex] : RANGE_CM[rangeIndex];
  int step = top / 4;
  String unit = useInches ? " in" : " cm";

  boolean warnIsGridRing = false;
  for (int v = step; v <= top; v += step) {
    float cm = useInches ? v * CM_PER_IN : v;
    boolean isWarn = abs(cm - WARN_CM) < 1;
    if (isWarn) warnIsGridRing = true;

    float d = 2 * cm * radius / rangeCm;
    noFill();
    stroke(isWarn ? WARN_RING : GRID);
    strokeWeight(v == top ? 2 : 1);
    arc(centerX, centerY, d, d, PI, TWO_PI);

    noStroke();
    fill(isWarn ? WARN_TEXT : GRID_TEXT);
    textAlign(CENTER, TOP);
    text(v + unit, toScreenX(0, cm), centerY + 8);
  }

  // If the warning distance isn't one of the rings, draw it separately
  // (labelled on the left so it can't overlap the ring labels on the right)
  if (!warnIsGridRing && WARN_CM < rangeCm) {
    float d = 2 * WARN_CM * radius / rangeCm;
    noFill();
    stroke(WARN_RING);
    strokeWeight(1);
    arc(centerX, centerY, d, d, PI, TWO_PI);
    noStroke();
    fill(WARN_TEXT);
    textAlign(CENTER, TOP);
    text(distanceText(WARN_CM), toScreenX(180, WARN_CM), centerY + 8);
  }

  stroke(GRID);
  strokeWeight(1);
  for (int angle = 0; angle <= 180; angle += 30) {
    float c = cos(radians(angle)), s = sin(radians(angle));
    line(centerX, centerY, centerX + c * radius, centerY - s * radius);

    noStroke();
    fill(GRID_TEXT);
    textAlign(CENTER, CENTER);
    text(angle + "°", centerX + c * (radius + 34), centerY - s * (radius + 34));
    stroke(GRID);
  }
  textAlign(LEFT, BASELINE);
}

// 255 when just seen, fading to 0 after FADE_MS
float glowAt(int angle) {
  return constrain(map(millis() - seenAtMs[angle], 0, FADE_MS, 255, 0), 0, 255);
}

// True if a recent reading a few degrees away saw something at about the same distance.
// Real objects are wider than 1 degree, so a reading with no neighbor is usually a stray echo.
boolean hasNeighbor(int angle) {
  int cm = distances[angle];
  for (int n = angle - NEIGHBOR_DEG; n <= angle + NEIGHBOR_DEG; n++) {
    if (n == angle || n < 0 || n > 180) continue;
    if (inRange(distances[n]) && abs(distances[n] - cm) <= NEIGHBOR_CM && glowAt(n) > 0) return true;
  }
  return false;
}

// Should the reading at this angle be drawn? While the sensor is held still, only one angle
// gets new readings, so that angle is always shown even without a neighbor.
boolean passesFilter(int angle) {
  return hasNeighbor(angle) || (selectedMode >= 0 && angle == currentAngle);
}

// Average of this reading and nearby readings from the same object.
// The sensor jitters by a few cm, so this turns a zig-zag into a smooth outline.
float smoothedCm(int angle) {
  int cm = distances[angle];
  float sum = 0;
  int count = 0;
  for (int n = angle - NEIGHBOR_DEG; n <= angle + NEIGHBOR_DEG; n++) {
    if (n < 0 || n > 180) continue;
    if (inRange(distances[n]) && abs(distances[n] - cm) <= NEIGHBOR_CM && glowAt(n) > 0) {
      sum += distances[n];
      count++;
    }
  }
  return count > 0 ? sum / count : cm;
}

// One object outline being built: its points (x, y, and glow in z) and its last reading
class Outline {
  ArrayList<PVector> points = new ArrayList<PVector>();
  int lastAngle, lastCm;
  boolean near;
  float lastGlow;
}

// Objects are drawn as smooth outlines: readings next to each other are joined into one
// curved line, so a hand or a box shows as one clean shape instead of a string of dots.
// Yellow = in range, red = closer than WARN_CM. Old readings fade out.
void drawObjects() {
  ArrayList<Outline> open = new ArrayList<Outline>();  // Outlines that can still grow

  for (int angle = 0; angle <= 180; angle++) {
    int cm = distances[angle];
    float glow = glowAt(angle);
    if (!inRange(cm) || glow <= 0 || !passesFilter(angle)) continue;
    boolean near = cm < WARN_CM;

    // Which outline does this reading continue? (a few degrees on, about the same distance)
    Outline match = null;
    for (Outline o : open) {
      if (angle - o.lastAngle <= NEIGHBOR_DEG && abs(cm - o.lastCm) <= NEIGHBOR_CM) {
        if (match == null || abs(cm - o.lastCm) < abs(cm - match.lastCm)) match = o;
      }
    }

    // Same object but a new color or brightness: finish that piece, and start the next one
    // where it ended (so there is no gap)
    if (match != null && (match.near != near || abs(match.lastGlow - glow) >= 60)) {
      PVector end = match.points.get(match.points.size() - 1);
      drawOutline(match.points, match.near);
      open.remove(match);
      match = new Outline();
      match.points.add(end);
      open.add(match);
    }
    if (match == null) {
      match = new Outline();
      open.add(match);
    }

    float smooth = smoothedCm(angle);
    match.points.add(new PVector(toScreenX(angle, smooth), toScreenY(angle, smooth), glow));
    match.lastAngle = angle;
    match.lastCm = cm;
    match.near = near;
    match.lastGlow = glow;

    // Outlines that are too far behind can't grow any more: draw them
    for (int i = open.size() - 1; i >= 0; i--) {
      if (angle - open.get(i).lastAngle > NEIGHBOR_DEG) {
        drawOutline(open.get(i).points, open.get(i).near);
        open.remove(i);
      }
    }
  }
  for (Outline o : open) drawOutline(o.points, o.near);
}

// Draws one object outline: a soft wide glow, then the line itself on top
void drawOutline(ArrayList<PVector> outline, boolean near) {
  if (outline.size() == 0) return;
  float glow = 0;
  for (PVector p : outline) glow += p.z;
  glow /= outline.size();
  color c = near ? NEAR_COLOR : FAR_COLOR;

  // Round off small corners: move each point (except the ends) halfway toward the average of its neighbors
  ArrayList<PVector> points = new ArrayList<PVector>();
  for (int i = 0; i < outline.size(); i++) {
    PVector p = outline.get(i);
    if (i == 0 || i == outline.size() - 1) {
      points.add(p);
    } else {
      PVector before = outline.get(i - 1), after = outline.get(i + 1);
      points.add(new PVector((2 * p.x + before.x + after.x) / 4, (2 * p.y + before.y + after.y) / 4));
    }
  }
  outline = points;

  noFill();
  strokeCap(ROUND);
  strokeJoin(ROUND);
  PVector first = outline.get(0);
  PVector last = outline.get(outline.size() - 1);

  for (int pass = 0; pass < 2; pass++) {
    stroke(c, pass == 0 ? glow * 0.22 : glow);
    strokeWeight(pass == 0 ? 18 : 6);
    if (outline.size() == 1) {
      point(first.x, first.y);
      continue;
    }
    beginShape();
    curveVertex(first.x, first.y);  // The first and last points are repeated so the curve reaches them
    for (PVector p : outline) curveVertex(p.x, p.y);
    curveVertex(last.x, last.y);
    endShape();
  }
}

// Fading green wedge behind the sweep line (the "afterglow").
// Drawn as many see-through wedges stacked on top of each other: the area right behind the
// line is covered by all of them (brightest), the far end by just one (faintest).
void drawSweepTrail() {
  if (selectedMode >= 0) return;  // No trail while the sensor is held at one angle
  noStroke();
  fill(SWEEP, 3);
  for (int i = 1; i <= TRAIL_DEG; i++) {
    float a = currentAngle;
    float b = currentAngle - sweepDirection * i;
    float lo = constrain(min(a, b), 0, 180);
    float hi = constrain(max(a, b), 0, 180);
    if (hi - lo < 0.5) continue;  // Stop at the edge of the radar
    arc(centerX, centerY, 2 * radius, 2 * radius, radians(-hi), radians(-lo), PIE);
  }
}

// The sensor's sound spreads out in a cone about 30° wide (15° each side), not a thin line.
// Anything inside the cone can send the echo back, so the sensor knows HOW FAR the nearest
// thing is, but not exactly WHERE in the cone it is. The colored arc shows every spot it could be.
void drawBeam() {
  if (!showBeam) return;
  float lo = constrain(currentAngle - BEAM_HALF_DEG, 0, 180);
  float hi = constrain(currentAngle + BEAM_HALF_DEG, 0, 180);

  noStroke();
  fill(SWEEP, 16);
  arc(centerX, centerY, 2 * radius, 2 * radius, radians(-hi), radians(-lo), PIE);

  // Dashed edges of the cone (skipped where the cone is cut off by the edge of the radar)
  stroke(SWEEP, 90);
  strokeWeight(1);
  for (float edge = currentAngle - BEAM_HALF_DEG; edge <= currentAngle + BEAM_HALF_DEG; edge += 2 * BEAM_HALF_DEG) {
    if (edge < 0 || edge > 180) continue;
    float c = cos(radians(edge)), s = sin(radians(edge));
    for (float r = 10; r < radius; r += 16) {
      float r2 = min(r + 8, radius);
      line(centerX + c * r, centerY - s * r, centerX + c * r2, centerY - s * r2);
    }
  }

  // Where the echo could have come from
  if (receiving() && inRange(currentDistance)) {
    color col = currentDistance < WARN_CM ? NEAR_COLOR : FAR_COLOR;
    float d = 2 * currentDistance * radius / rangeCm;
    noFill();
    stroke(col, 110);
    strokeWeight(3);
    strokeCap(ROUND);
    arc(centerX, centerY, d, d, radians(-hi), radians(-lo));
  }
}

// Finds the nearest object still on screen (used by the marker and the info bar)
void findNearest() {
  nearestAngle = -1;
  for (int a = 0; a <= 180; a++) {
    if (inRange(distances[a]) && passesFilter(a) && glowAt(a) > 0) {
      if (nearestAngle < 0 || distances[a] < distances[nearestAngle]) nearestAngle = a;
    }
  }
}

// Pulsing ring and distance label on the nearest object
void drawNearestMarker() {
  if (nearestAngle < 0) return;
  int cm = distances[nearestAngle];
  float sx = toScreenX(nearestAngle, smoothedCm(nearestAngle));
  float sy = toScreenY(nearestAngle, smoothedCm(nearestAngle));
  color col = cm < WARN_CM ? NEAR_COLOR : FAR_COLOR;

  float grow = (millis() % 1200) / 1200.0;  // 0 -> 1 every 1.2 seconds
  noFill();
  strokeWeight(2);
  stroke(col, 220 * (1 - grow));
  ellipse(sx, sy, 18 + 34 * grow, 18 + 34 * grow);  // Ring that grows and fades, like a ping
  stroke(col);
  ellipse(sx, sy, 18, 18);

  String label = "NEAREST  " + distanceText(cm);
  textSize(14);
  float w = textWidth(label) + 18;
  float lx = sx + 16;
  float ly = sy - 38;
  if (lx + w > PAGE_W - 20) lx = sx - 16 - w;   // Keep the label on the page
  if (ly < CONTROLS_BOTTOM + 8) ly = sy + 14;
  noStroke();
  fill(0, 200);
  rect(lx, ly, w, 26, 6);
  fill(col);
  textAlign(LEFT, CENTER);
  text(label, lx + 9, ly + 12);
  textAlign(LEFT, BASELINE);
}

// Bright line showing where the sensor is pointing right now
void drawSweepLine() {
  stroke(SWEEP);
  strokeWeight(3);
  line(centerX, centerY, toScreenX(currentAngle, rangeCm), toScreenY(currentAngle, rangeCm));
  noStroke();
  fill(SWEEP);
  ellipse(centerX, centerY, 12, 12);
}

// While the sensor is held at one angle, the object it sees is a single reading, which would be
// a tiny dot under the sweep line. Draw it as a short arc across the sensor's beam instead.
void drawHeldBlip() {
  if (selectedMode < 0 || !receiving() || !inRange(currentDistance)) return;
  color c = currentDistance < WARN_CM ? NEAR_COLOR : FAR_COLOR;
  float d = 2 * currentDistance * radius / rangeCm;
  noFill();
  strokeCap(ROUND);
  stroke(c, 70);
  strokeWeight(18);
  arc(centerX, centerY, d, d, radians(-currentAngle - 6), radians(-currentAngle + 6));
  stroke(c);
  strokeWeight(6);
  arc(centerX, centerY, d, d, radians(-currentAngle - 6), radians(-currentAngle + 6));
}

// ----- Bars -----

// Bar across the top: project name on the left, team on the right
void drawTitleBar() {
  noStroke();
  fill(0);
  rect(0, 0, PAGE_W, TITLE_BAR_H);
  stroke(GRID);
  strokeWeight(1);
  line(0, TITLE_BAR_H, PAGE_W, TITLE_BAR_H);

  noStroke();
  fill(SWEEP);
  textSize(30);
  textAlign(LEFT, CENTER);
  text("SPARTAN ECHO", 30, TITLE_BAR_H / 2 - 2);

  fill(GRID_TEXT);
  textSize(16);
  text("Ultrasonic Radar  |  Tech 60  |  SJSU", 270, TITLE_BAR_H / 2);

  textAlign(RIGHT, CENTER);
  text("Subir Khan & Dhiryen Moorthi", PAGE_W - 30, TITLE_BAR_H / 2);
  textAlign(LEFT, BASELINE);
}

// Two rows of buttons under the title bar, plus a hint for the mouse and keys
void drawControls() {
  noStroke();
  fill(0);
  rect(0, TITLE_BAR_H + 1, PAGE_W, 2 * CONTROL_ROW_H - 1);
  stroke(GRID);
  strokeWeight(1);
  line(0, CONTROLS_BOTTOM, PAGE_W, CONTROLS_BOTTOM);

  float mid1 = TITLE_BAR_H + CONTROL_ROW_H / 2;
  float mid2 = mid1 + CONTROL_ROW_H;
  noStroke();
  fill(GRID_TEXT);
  textSize(14);
  textAlign(LEFT, CENTER);
  text("SENSOR", 30, mid1);
  text("BEAM", 652, mid1);
  text("SPEED", 868, mid1);
  text("RANGE", 30, mid2);
  text("UNITS", 362, mid2);
  text("BUZZER", 550, mid2);

  textAlign(CENTER, CENTER);
  for (UiButton b : buttons) {
    boolean selected = b.isSelected();
    boolean over = b.isMouseOver();
    color on = (b.group.equals("buzzer") && b.value == 0) ? FAR_COLOR : SWEEP;  // "Buzzer off" stands out
    strokeWeight(1);
    stroke(selected || over ? on : GRID);
    fill(selected ? on : color(0));
    rect(b.x, b.y, b.w, BUTTON_H, 6);
    fill(selected ? BG : (over ? on : GRID_TEXT));
    text(b.label(), b.x + b.w / 2, b.y + BUTTON_H / 2 - 1);
  }

  fill(GRID_TEXT);
  textSize(13);
  textAlign(RIGHT, CENTER);
  text("Click radar to aim     ← →  turn     F  full screen     P  screenshot", PAGE_W - 30, mid2);
  textAlign(LEFT, BASELINE);
}

// Bar across the bottom: angle, distance, nearest object and a CLEAR / OBJECT CLOSE badge
void drawInfoBar() {
  float top = PAGE_H - INFO_BAR_H;
  noStroke();
  fill(0);
  rect(0, top, PAGE_W, INFO_BAR_H);
  stroke(GRID);
  strokeWeight(1);
  line(0, top, PAGE_W, top);

  float mid = top + INFO_BAR_H / 2;
  noStroke();
  textAlign(LEFT, CENTER);
  textSize(14);
  fill(GRID_TEXT);
  text(selectedMode < 0 ? "ANGLE (SWEEP)" : "ANGLE (HELD)", 40, mid - 16);
  text("DISTANCE", 200, mid - 16);
  text("NEAREST OBJECT", 420, mid - 16);

  textSize(26);
  fill(SWEEP);
  text(currentAngle + "°", 40, mid + 12);
  text(receiving() && inRange(currentDistance) ? distanceText(currentDistance) : "--", 200, mid + 12);

  text(nearestAngle < 0 ? "none" : distanceText(distances[nearestAngle]) + " at " + nearestAngle + "°", 420, mid + 12);

  // Status badge
  String status;
  color badge;
  if (port == null) {
    status = "NO ARDUINO - CHECK USB CABLE";
    badge = color(120);
  } else if (!receiving()) {
    // Just opened (the Arduino takes ~2 s to restart), or the messages stopped
    status = lastMessageMs < portOpenedMs ? "CONNECTING..." : "NO SIGNAL - CHECK USB CABLE";
    badge = color(200, 140, 0);
  } else if (isAlert()) {
    status = "OBJECT CLOSE  " + distanceText(currentDistance);
    badge = lerpColor(NEAR_COLOR, color(255, 130, 130), pulse());
  } else {
    status = "CLEAR";
    badge = color(0, 170, 70);
  }
  textSize(20);
  float w = textWidth(status) + 40;
  float x = PAGE_W - 40 - w;
  if (isAlert()) {
    fill(NEAR_COLOR, 90 * pulse());  // Pulsing glow around the badge
    rect(x - 6, mid - 26, w + 12, 52, 12);
  }
  fill(badge);
  rect(x, mid - 20, w, 40, 8);
  fill(255);
  textAlign(CENTER, CENTER);
  text(status, x + w / 2, mid - 2);
  textAlign(LEFT, BASELINE);
}

// "Screenshot saved" note in the top-left corner of the radar for a moment after pressing P
void drawSavedMessage() {
  if (millis() > savedMessageUntil) return;
  String msg = "Saved to Desktop: " + savedFile;
  textSize(15);
  float w = textWidth(msg) + 28;
  noStroke();
  fill(0, 210);
  rect(24, CONTROLS_BOTTOM + 14, w, 32, 8);
  fill(SWEEP);
  textAlign(LEFT, CENTER);
  text(msg, 38, CONTROLS_BOTTOM + 29);
  textAlign(LEFT, BASELINE);
}
