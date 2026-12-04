// Button + joystick + IMU test for ESP32. Open Serial Monitor at 115200.
// Press every button once; the sketch tracks which are confirmed.
// Serial commands:
//   's' = show checklist
//   'j' = toggle joystick printing
//   'g' = toggle gyro printing (BNO080)
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>

const int JOY_X = 34, JOY_Y = 35, JOY_SW = 16;
const int BUZZER_PIN = 2;
const int SDA_PIN = 21, SCL_PIN = 22;

const int buttonPins[] = {13, 14, 25, 26, 27, 32, 33, 17, 18, 19, 23, 4, 12, 15, 5};
const char* buttonNames[] = {"A", "B", "X", "Y", "L", "ZL", "R", "ZR",
                             "UP", "DOWN", "LEFT", "RIGHT", "HOME", "START", "BACK"};
const int N = sizeof(buttonPins) / sizeof(buttonPins[0]);

bool raw[N], stable[N], tested[N];
unsigned long changed[N];
bool swRaw = false, swStable = false, swTested = false;
unsigned long swChanged = 0;
bool joyPrint = false;

int xMin = 4095, xMax = 0, yMin = 4095, yMax = 0;
unsigned long lastJoyPrint = 0;

// IMU
BNO080 imu;
bool imuOk = true;
bool imuPrint = true;
bool imuMoved = false;
unsigned long lastImuPrint = 0;
float gx = 0, gy = 0, gz = 0;  // deg/s

void beep(int frequency, int durationMs) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  tone(BUZZER_PIN, frequency);
  delay(durationMs);
  noTone(BUZZER_PIN);
#else
  ledcAttachPin(BUZZER_PIN, 0);
  ledcWriteTone(0, frequency);
  delay(durationMs);
  ledcWriteTone(0, 0);
  ledcDetachPin(BUZZER_PIN);
#endif
  digitalWrite(BUZZER_PIN, LOW);
}

void printChecklist() {
  int done = (swTested ? 1 : 0) + (imuMoved ? 1 : 0);
  for (int i = 0; i < N; i++) if (tested[i]) done++;
  Serial.printf("\n--- %d/%d tested ---\n", done, N + 2);
  Serial.print("Still untested: ");
  bool any = false;
  for (int i = 0; i < N; i++) if (!tested[i]) { Serial.print(buttonNames[i]); Serial.print(" "); any = true; }
  if (!swTested) { Serial.print("JOYSTICK_SW "); any = true; }
  if (!imuMoved) { Serial.print("IMU "); any = true; }
  if (!any) Serial.print("none, everything works!");
  Serial.println("\n");
}

void scanI2C() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", addr);
      found++;
    }
  }
  if (!found) Serial.println("  nothing found: check SDA/SCL wiring, 3V3, GND and solder joints");
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== BUTTON + JOYSTICK + IMU TEST ===");

  for (int i = 0; i < N; i++) {
    pinMode(buttonPins[i], buttonPins[i] >= 34 ? INPUT : INPUT_PULLUP);  // GPIO 34-39 have no internal pull-up
    raw[i] = stable[i] = (digitalRead(buttonPins[i]) == LOW);
    changed[i] = millis();
    tested[i] = false;
    if (stable[i]) Serial.printf("WARNING: %s (GPIO %d) reads pressed at boot. Short to GND or stuck?\n",
                                 buttonNames[i], buttonPins[i]);
  }
  pinMode(JOY_SW, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  scanI2C();

  imuOk = imu.begin(0x4B, Wire);
  if (!imuOk) imuOk = imu.begin(0x4A, Wire);
  if (imuOk) {
    imu.enableGyro(10);  // 10 ms update rate
    Serial.println("BNO080 OK. Send 'g' to stream gyro, then rotate the board.");
  } else {
    Serial.println("BNO080 NOT FOUND");
  }

  printChecklist();
}

void loop() {
  unsigned long now = millis();

  // Buttons
  for (int i = 0; i < N; i++) {
    bool p = (digitalRead(buttonPins[i]) == LOW);
    if (p != raw[i]) { raw[i] = p; changed[i] = now; }
    if (raw[i] != stable[i] && now - changed[i] >= 15) {
      stable[i] = raw[i];
      Serial.printf("%-6s (GPIO %2d) %s\n", buttonNames[i], buttonPins[i],
                    stable[i] ? "PRESSED" : "released");
      if (stable[i]) {
        beep(2000, 15);
        if (!tested[i]) { tested[i] = true; printChecklist(); }
      }
    }
  }

  // Joystick press
  bool sp = (digitalRead(JOY_SW) == LOW);
  if (sp != swRaw) { swRaw = sp; swChanged = now; }
  if (swRaw != swStable && now - swChanged >= 15) {
    swStable = swRaw;
    Serial.println(swStable ? "JOYSTICK_SW PRESSED" : "JOYSTICK_SW released");
    if (swStable && !swTested) { swTested = true; printChecklist(); }
  }

  // Joystick axes
  int x = analogRead(JOY_X), y = analogRead(JOY_Y);
  xMin = min(xMin, x); xMax = max(xMax, x);
  yMin = min(yMin, y); yMax = max(yMax, y);
  if (joyPrint && now - lastJoyPrint >= 300) {
    lastJoyPrint = now;
    Serial.printf("Joystick X=%4d (min %4d max %4d)  Y=%4d (min %4d max %4d)\n",
                  x, xMin, xMax, y, yMin, yMax);
  }

  // IMU
  if (imuOk) {
    while (imu.dataAvailable()) {
      gx = imu.getGyroX() * RAD_TO_DEG;
      gy = imu.getGyroY() * RAD_TO_DEG;
      gz = imu.getGyroZ() * RAD_TO_DEG;
    }
    if (!imuMoved && (fabsf(gx) > 30 || fabsf(gy) > 30 || fabsf(gz) > 30)) {
      imuMoved = true;
      Serial.println("IMU TESTED: gyro responds to motion!");
      printChecklist();
    }
    if (imuPrint && now - lastImuPrint >= 200) {
      lastImuPrint = now;
      Serial.printf("Gyro dps  X=%7.1f  Y=%7.1f  Z=%7.1f\n", gx, gy, gz);
    }
  }

  // Serial commands
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') printChecklist();
    if (c == 'j') joyPrint = !joyPrint;
    if (c == 'g') imuPrint = !imuPrint;
  }
}