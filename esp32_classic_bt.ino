// ESP32 Bluetooth car with OLED + Ultrasonic + L298N control
// Displays mode banners, centered direction arrows, larger centered movement text, and distance.
// Uses ledc PWM for motor speed on ESP32.
// Includes distance telemetry transmission over Bluetooth Serial.

#include <BluetoothSerial.h>
BluetoothSerial BT;

// OLED
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ===== MOTOR DRIVER PINS =====
#define enA  5     // Enable/speed motors Right  (PWM)
#define in1 15
#define in2 16
#define in3 17
#define in4 19
#define enB  18    // Enable/speed motors Left   (PWM)

// PWM (ledc) channels and resolution
const int PWM_CH_A = 0;
const int PWM_CH_B = 1;
const int PWM_FREQ = 20000; // 20 kHz
const int PWM_RES = 8;      // 8-bit resolution (0-255)

// ===== Ultrasonic Pins =====
#define trigger 14
#define echoPin 27

// State
int mode = 0;
int Speed = 130;
int bt_data = 0;

// display behavior state
int prevMode = -1;
int prevBtData = -1;
unsigned long modeBannerMillis = 0;
bool showingModeBanner = false;

// direction display timing
bool directionShown = false;
unsigned long directionShownMillis = 0;
const unsigned long DIRECTION_DISPLAY_MS = 400; // show arrow for 400 ms

// Telemetry transmit interval
unsigned long lastTelemetryMillis = 0;
const unsigned long TELEMETRY_INTERVAL_MS = 100; // send distance every 100 ms

// Automatic mode parameters
const long AUTO_THRESHOLD = 30;   // cm threshold for obstacle
const unsigned long AUTO_TURN_MS = 350; // how long to turn left when obstacle detected

// Function Prototypes
long Ultrasonic_read();
void showModeBanner(const char* msg);
void showDistance(long d);
void showDirectionAndDistance(int direction, long d);
void forword();
void backword();
void turnLeft();
void turnRight();
void Stop();
void forword_auto();
void initMotorPWM(int pin, int channel);
void setMotorSpeed(int pin, int channel, int speedVal);

#include <esp_arduino_version.h>

void initMotorPWM(int pin, int channel) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
  ledcSetup(channel, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, channel);
#endif
}

void setMotorSpeed(int pin, int channel, int speedVal) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(pin, speedVal);
#else
  ledcWrite(channel, speedVal);
#endif
}

void setup() {
  Serial.begin(115200);
  BT.begin("TECHY_ROBOT1"); // Bluetooth name

  // Pins
  pinMode(trigger, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  // Setup PWM channels and attach pins
  initMotorPWM(enA, PWM_CH_A);
  initMotorPWM(enB, PWM_CH_B);

  // OLED Init
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED Failed!");
    while (1);
  }

  // --- Welcome sequence ---
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(10, 10);
  display.print("Welcome");
  display.display();
  delay(1200);

  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(0, 10);
  display.print("Bluetooth");
  display.setCursor(0, 34);
  display.setTextSize(2);
  display.print("Car");
  display.display();
  delay(1200);

  // initial values
  prevMode = mode;
  prevBtData = -1;
}

void loop() {
  // Read ultrasonic once per loop
  long dist = Ultrasonic_read();

  // ===== SEND TELEMETRY DATA =====
  // Sends current distance reading to connected Bluetooth client
  if (millis() - lastTelemetryMillis >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMillis = millis();
    BT.println(dist);
  }

  // ===== RECEIVE BLUETOOTH DATA =====
  if (BT.available()) {
    bt_data = BT.read();
    Serial.print("BT: ");
    Serial.println(bt_data);

    if (bt_data > 20) {
      Speed = bt_data;  // speed control by sending a value >20
      // clamp just in case
      if (Speed < 0) Speed = 0;
      if (Speed > 255) Speed = 255;
    }
  }

  // ===== MODES =====
  if (bt_data == 8) { mode = 0; Stop(); }        // Manual
  if (bt_data == 9) { mode = 1; Speed = 150; }   // Reserved
  if (bt_data == 10) { mode = 2; Speed = 255; }   // Auto obstacle

  // write PWM using ledc (0-255)
  setMotorSpeed(enA, PWM_CH_A, Speed);
  setMotorSpeed(enB, PWM_CH_B, Speed);

  // If mode changed, show 1s banner
  if (mode != prevMode) {
    showingModeBanner = true;
    modeBannerMillis = millis();
    if (mode == 0) {
      showModeBanner("Manual    Mode");
    } else if (mode == 2) {
      showModeBanner("Automatic Mode");
    } else {
      showModeBanner("Mode Changed");
    }
    prevMode = mode;
  }

  // If banner is showing and 1 second passed, clear and continue
  if (showingModeBanner && (millis() - modeBannerMillis > 1000)) {
    showingModeBanner = false;
    display.clearDisplay();
    display.display();
  }

  // Clear directionShown if time elapsed
  if (directionShown && (millis() - directionShownMillis > DIRECTION_DISPLAY_MS)) {
    directionShown = false;
    // If not showing a mode banner, refresh distance display
    if (!showingModeBanner) {
      showDistance(dist);
    }
  }

  // ===== MANUAL MODE =====
  if (mode == 0) {
    // movement commands
    if (bt_data == 1) {
      forword();
      showDirectionAndDistance(0, dist);   // 0 = forward arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 2) {
      backword();
      showDirectionAndDistance(2, dist);   // 2 = backward arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 3) {
      turnLeft();
      showDirectionAndDistance(3, dist);   // 3 = left arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 4) {
      turnRight();
      showDirectionAndDistance(1, dist);   // 1 = right arrow
      directionShown = true;
      directionShownMillis = millis();
    }
    else if (bt_data == 5) {
      Stop();
      showDirectionAndDistance(4, dist);   // 4 = stop
      directionShown = true;
      directionShownMillis = millis();
    }

    // Reset bt_data after processing so it doesn't trigger repeatedly.
    // Use -1 to represent "processed".
    if (bt_data >= 1 && bt_data <= 5) {
      bt_data = -1;
    }

    prevBtData = bt_data;
  }

  // ===== AUTO OBSTACLE MODE =====
  if (mode == 2) {
    if (dist > AUTO_THRESHOLD) {
      forword_auto();
    } else {
      Stop();
      delay(40);
      turnLeft();
      setMotorSpeed(enA, PWM_CH_A, Speed);
      setMotorSpeed(enB, PWM_CH_B, Speed);
      delay(AUTO_TURN_MS);
      forword_auto();
    }

    if (!showingModeBanner) {
      showDistance(dist);
    }
  }

  // Only show distance in manual/reserved modes if we did NOT just draw the direction
  if (!showingModeBanner) {
    if (mode == 0) {
      if (!directionShown) {
        showDistance(dist);
      }
    } else if (mode != 2) {
      showDistance(dist);
    }
  }

  delay(40);
}

// ===== OLED / DISPLAY HELPERS =====

void showModeBanner(const char* msg) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(0, 18);
  display.print(msg);
  display.display();
}

void showDistance(long d) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.print("Dist:");
  display.setCursor(0, 24);
  display.setTextSize(2);
  if (d >= 999) {
    display.print("---");
  } else {
    display.print(d);
  }
  display.setTextSize(2);
  display.print(" cm");
  display.display();
}

// ===== UPDATED: Centered arrow + larger centered movement text =====
void showDirectionAndDistance(int direction, long d) {
  display.clearDisplay();
  display.setTextColor(WHITE);

  int cx = SCREEN_WIDTH / 2;
  int cy = 24;

  if (direction == 0) {
    display.fillTriangle(cx, cy - 18, cx - 16, cy + 12, cx + 16, cy + 12, WHITE);
  } 
  else if (direction == 2) {
    display.fillTriangle(cx, cy + 18, cx - 16, cy - 12, cx + 16, cy - 12, WHITE);
  } 
  else if (direction == 1) {
    display.fillTriangle(cx + 18, cy, cx - 12, cy - 16, cx - 12, cy + 16, WHITE);
  } 
  else if (direction == 3) {
    display.fillTriangle(cx - 18, cy, cx + 12, cy - 16, cx + 12, cy + 16, WHITE);
  } 
  else {
    display.fillRect(cx - 14, cy - 14, 28, 28, WHITE);
  }

  String label;
  switch (direction) {
    case 0: label = "FORWARD"; break;
    case 1: label = "RIGHT"; break;
    case 2: label = "BACK"; break;
    case 3: label = "LEFT"; break;
    default: label = "STOP"; break;
  }

  int ts = 2;
  int charWidth = 6 * ts;
  int textWidth = label.length() * charWidth;
  int textX = (SCREEN_WIDTH - textWidth) / 2;
  if (textX < 0) textX = 0;
  display.setTextSize(ts);
  display.setCursor(textX, 48);
  display.print(label);

  display.setTextSize(1);
  display.setCursor(78, 0);
  display.print("Dist:");

  display.setCursor(78, 10);
  display.setTextSize(2);
  if (d >= 999) {
    display.print("---");
  } else {
    display.print(d);
  }
  display.setTextSize(1);
  display.print("cm");

  display.display();
}

// ===== ULTRASONIC FUNCTION =====
long Ultrasonic_read() {
  digitalWrite(trigger, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return 999;
  return duration / 29 / 2;
}

// ===== MOTOR CONTROL =====
void forword() {
  // Old turnLeft: goes forward
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void backword() {
  // Old turnRight: goes backward
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void turnLeft() {
  // Old backword: turns left
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnRight() {
  // Old forword: turns right
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void Stop() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}

void forword_auto() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}
