/*
  Front distance sensor for the RC car: MaxBotix XL-MaxSonar-EZ4 (MB1240) -> Arduino Nano -> Pi (USB).

  Wiring (sensor pin numbers are printed on the sensor board):
    Sensor pin 7 (GND) -> Nano GND
    Sensor pin 6 (+5)  -> Nano 5V          (powered from the Nano, see README "Distance sensor")
    Sensor pin 2 (PW)  -> Nano D2          (pulse width: 58 us per cm)
    Sensor pin 4 (RX)  -> not connected    (open = sensor ranges continuously, ~10 Hz)
    Nano USB           -> Pi USB port

  Output on USB serial (115200 baud), one line per reading:
    DIST:123        distance in cm
  When the sensor gives no valid pulse, NOTHING is sent. The Pi then treats the distance as
  "no data" after DISTANCE_MAX_AGE_S and stops forward driving: missing data is never "free road".

  The MB1240 measures 20..765 cm. Anything closer than ~20 cm is reported as ~20 cm.
*/

const uint8_t PW_PIN = 2;
const unsigned long BAUD = 115200;

const float US_PER_CM = 58.0;              // MB1240 datasheet: 58 us per cm
const unsigned long PULSE_TIMEOUT_US = 60000UL;  // longest valid pulse ~44 ms (765 cm), plus margin
const int MIN_CM = 15;                     // below/above this the pulse is not a real reading
const int MAX_CM = 800;

void setup() {
  Serial.begin(BAUD);
  pinMode(PW_PIN, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  // The sensor needs ~250 ms after power-up for its first reading (and calibrates on it).
  delay(300);
  Serial.println("READY ultrasonic_nano MB1240");  // ignored by the Pi (no "DIST:" prefix)
}

void loop() {
  // Waits for the next HIGH pulse; the sensor sends one per measurement cycle (~100 ms).
  unsigned long pulse_us = pulseIn(PW_PIN, HIGH, PULSE_TIMEOUT_US);
  if (pulse_us == 0) {
    digitalWrite(LED_BUILTIN, LOW);         // LED off = no signal from the sensor
    return;
  }

  int cm = (int)(pulse_us / US_PER_CM + 0.5);
  if (cm < MIN_CM || cm > MAX_CM) {
    return;
  }

  digitalWrite(LED_BUILTIN, HIGH);          // LED on = sensor delivers readings
  Serial.print("DIST:");
  Serial.println(cm);
}
