# Spartan Echo: Ultrasonic Radar

Tech 60 (Intro to Electronics, SJSU) final project by Subir Khan and Dhiryen Moorthi.

An HC-SR04 ultrasonic sensor rides on an SG90 servo that sweeps 0° → 180° → 0°.
At every degree the Arduino measures the distance, lights a red LED if something is closer than
30 cm (green LED otherwise), and sends `angle,distance.` to a laptop.
The buzzer works like a car parking sensor: it beeps faster as the object gets closer and stays
on solid under 10 cm.
A Processing sketch on the laptop draws a live radar screen (60 cm range) and can tell the
sensor to sweep or to hold one angle.

```
radar_arduino/radar_arduino.ino   Arduino sketch (sensor, servo, LEDs, buzzer)
radar_display/radar_display.pde   Processing sketch (radar screen)
```

## Wiring

| Part | Arduino pin | Notes |
|---|---|---|
| HC-SR04 Trig | D10 | VCC → 5V, GND → GND |
| HC-SR04 Echo | D11 | |
| SG90 servo signal (orange) | D12 | Red → 5V, brown → GND |
| Green LED + 220 Ω | D5 | Area clear |
| Red LED + 220 Ω | D6 | Object under 30 cm |
| Passive buzzer | D9 | Driven with `tone()` at 2 kHz (stays silent with a plain HIGH) |
| 470 µF capacitor (optional) | 5V / GND rails | Smooths servo current spikes. Stripe (−) to GND |

LED long leg (+) goes to the pin through the 220 Ω resistor; short leg to GND.
The board is powered from the laptop's USB cable.

## 1. Upload the Arduino sketch

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Plug in the board. The ELEGOO Uno clone may need the **CH340 driver** if no port shows up.
3. Open `radar_arduino/radar_arduino.ino`.
4. **Tools → Board → Arduino Uno**, then **Tools → Port** → pick the board's port.
5. Click **Upload**.
6. Optional check: open **Tools → Serial Monitor** at **9600 baud**. You should see
   `0,0.1,0.2,45.` and so on scrolling by. **Close the Serial Monitor before step 2.**

## 2. Run the radar display

1. Install [Processing](https://processing.org/download).
2. Open `radar_display/radar_display.pde` and click **Run**.
3. The console at the bottom prints the available ports, for example:
   ```
   [0] "COM1"
   [1] "COM4"
   ```
4. If the radar doesn't move, stop the sketch, change `PORT_INDEX` near the top of the file to
   the number of your Arduino's port (the same one you picked in the Arduino IDE), and run again.

### Controls

| Control | What it does |
|---|---|
| **SENSOR: SWEEP** button or **S** key | Sensor sweeps back and forth (the default) |
| **SENSOR: 0° … 180°** buttons | Sensor stops and points at that angle |
| **BEAM: ON / OFF** | Show the sensor's sound beam: a cone about 30° wide. The colored arc inside it shows every spot the echo could have come from (the sensor knows how far, not exactly where in the cone) |
| Click on the radar | Sensor points where you clicked |
| **←** / **→** arrow keys | Turn the sensor 5° left / right |
| **SPEED: SLOW / NORMAL / FAST** | One sweep takes 9 s / 6 s / 3.5 s |
| **RANGE** | How far out the radar screen reaches (40 / 60 / 100 cm, or 16 / 24 / 40 in) |
| **UNITS: CM / IN** | Show distances in centimeters or inches |
| **BUZZER: ON / OFF** | Turn the buzzer on or off (the LEDs still work) |
| **F** key | Full screen on / off (**Esc** also leaves full screen) |
| **P** key | Save a screenshot to the Desktop |

When something is closer than 30 cm, the radar edges glow red and the status badge pulses,
faster as the object gets closer (like the buzzer). The nearest object gets a pulsing ring and
a distance label.

If the USB cable comes out, the badge turns amber ("NO SIGNAL"). Plug it back in and the
display reconnects by itself and sends the Arduino the current settings again.

The display sends commands to the Arduino as text lines:

| Command | Meaning |
|---|---|
| `S` | Sweep back and forth |
| `A90` | Hold the sensor at 90° (any angle 0–180) |
| `T6000` | Take 6000 ms for one sweep (2000–20000) |
| `B0` / `B1` | Buzzer off / on |

You can type the same lines into the Arduino Serial Monitor (set the line ending to "Newline").

**Only one program can use the serial port at a time.** If Processing shows "Port busy",
close the Arduino IDE Serial Monitor (or any other program using the port) and try again.

## 3. Make the Mac app (optional)

On a Mac with Apple Silicon and Processing 4 in `/Applications`, run:

```
./build_mac_app.sh ~/Desktop
```

This makes **Spartan Echo.app** (with the radar icon in `assets/`) on the Desktop. Leave out
`~/Desktop` to put it in `export/` instead. The app includes its own Java, so it runs without
Processing. On another Mac, the first time: right-click the app → **Open** → **Open**.

The script is needed because Processing 4.5.8's **Export Application** can't include Java on
this Mac: it exports without Java, then adds Processing's own Java, the icon and the name.

## Testing without the parts

The Arduino sketch can be built and simulated in [Tinkercad Circuits](https://www.tinkercad.com/circuits),
which has the Uno, HC-SR04, micro servo, LEDs and buzzer. The Processing display needs the real board.

## How the distance is calculated

The sensor sends out an ultrasonic pulse and the Echo pin stays HIGH until the echo returns.
Sound travels about 0.034 cm per microsecond, and the pulse goes there and back, so:

```
distance_cm = echo_time_us * 0.034 / 2
```

If no echo returns within 12 ms (about 2 m), the Arduino sends a distance of 0 (nothing detected).
