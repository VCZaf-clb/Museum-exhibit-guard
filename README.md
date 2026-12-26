# Museum-exhibit-guard
// a system that monitor distance of visitor to the display item.

#define BLYNK_TEMPLATE_ID "TMPL61ZR5fUgB"
#define BLYNK_TEMPLATE_NAME "Museum Exhibit Guard"
#define BLYNK_AUTH_TOKEN "blynk authentication token code"

#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <Servo.h>

// ==============================
// WIFI CONFIGURATION
// ==============================

char ssid[] = "wifi name";
char pass[] = "wifi password";

BlynkTimer timer;

// ==============================
// HARDWARE PIN CONFIGURATION
// ==============================

const int TRIG = D0;
const int ECHO = D1;    // Through voltage divider
const int PIR = D2;
const int BUTTON = D5;
const int SERVO_PIN = D6;
const int BUZZER = D7;
const int POT = A0;

const int SIGN_DOWN = 0;
const int SIGN_UP = 90;

// ==============================
// SYSTEM VARIABLES
// ==============================

Servo sign;

bool paused = false;
bool lastButton = HIGH;
bool visitor = false;
bool alarmActive = false;

long distance = 999;
int limit = 30;
int lastPotLimit = 30;

// Readable state for Serial Monitor
const char* state = "IDLE";

// Numeric state for Blynk V2
// 0 = IDLE
// 1 = VISITOR
// 2 = TOO CLOSE
// 3 = PAUSED

int stateCode = 0;

unsigned long lastConnectionAttempt = 0;
unsigned long lastSensorRead = 0;
unsigned long lastButtonChange = 0;
unsigned long pirStartTime = 0;

bool pirReady = false;

// ==============================
// ULTRASONIC SENSOR
// ==============================

long readDistance() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  long duration = pulseIn(ECHO, HIGH, 30000);

  if (duration == 0) {
    return 999;
  }

  return duration / 58;
}

// ==============================
// SEND DATA TO BLYNK
// ==============================

void sendSensorData() {

  if (!Blynk.connected()) {
    return;
  }

  // V0: Distance
  Blynk.virtualWrite(V0, constrain(distance, 0L, 400L));

  // V1: PIR Status
  Blynk.virtualWrite(V1, visitor ? 1 : 0);

  // V2: Guard Status
  Blynk.virtualWrite(V2, stateCode);

  // V3: Alarm Status
  Blynk.virtualWrite(V3, alarmActive ? 1 : 0);
}

// ==============================
// REMOTE PAUSE / RESUME
// ==============================

BLYNK_WRITE(V4) {

  paused = param.asInt() == 1;

  Serial.println(
    paused ? "Remote: PAUSED" : "Remote: RESUMED"
  );
}

// ==============================
// REMOTE WARNING DISTANCE
// ==============================

BLYNK_WRITE(V5) {

  limit = constrain(param.asInt(), 10, 50);

  // Update reference so potentiometer
  // does not immediately override remote value.
  lastPotLimit = map(
    analogRead(POT), 0, 1023, 10, 50
  );

  Serial.printf(
    "Remote warning distance: %d cm\n", limit
  );
}

// ==============================
// BLYNK CONNECTION SUCCESS
// ==============================

BLYNK_CONNECTED() {

  Serial.println("Blynk Cloud connected!");

  // Synchronise dashboard controls
  Blynk.virtualWrite(V4, paused ? 1 : 0);
  Blynk.virtualWrite(V5, limit);

  sendSensorData();
}

// ==============================
// CONNECTION MANAGEMENT
// ==============================

void maintainConnection() {

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (Blynk.connected()) {

    Blynk.run();

  } else if (
    millis() - lastConnectionAttempt >= 5000
  ) {

    lastConnectionAttempt = millis();
    Blynk.connect(100);
  }
}

// ==============================
// HARDWARE LOGIC
// ==============================

void updateHardware() {

  // PHYSICAL PAUSE BUTTON

  bool button = digitalRead(BUTTON);

  if (
    button == LOW &&
    lastButton == HIGH &&
    millis() - lastButtonChange >= 200
  ) {

    paused = !paused;
    lastButtonChange = millis();

    if (Blynk.connected()) {
      Blynk.virtualWrite(V4, paused ? 1 : 0);
    }
  }

  lastButton = button;

  // PHYSICAL POTENTIOMETER

  int potLimit = map(
    analogRead(POT), 0, 1023, 10, 50
  );

  // Only override remote setting when knob moves
  if (abs(potLimit - lastPotLimit) >= 2) { limit = potLimit;
    lastPotLimit = potLimit;

    if (Blynk.connected()) {
      Blynk.virtualWrite(V5, limit);
    }
  }

  // ULTRASONIC SENSOR

  distance = readDistance();

  // PIR SENSOR WARM-UP

  if (
    !pirReady &&
    millis() - pirStartTime >= 30000
  ) {

    pirReady = true;
    Serial.println("PIR Ready");
  }

  visitor = pirReady && digitalRead(PIR) == HIGH;

  // ==============================
  // DETERMINE SYSTEM STATE
  // ==============================

  if (paused) {

    state = "PAUSED";
    stateCode = 3;
    alarmActive = false;

    noTone(BUZZER);
    sign.write(SIGN_DOWN);

  } else if (distance <= limit) {

    state = "TOO CLOSE";
    stateCode = 2;
    alarmActive = true;

    tone(BUZZER, 2000);
    sign.write(SIGN_UP);

  } else if (visitor) {

    state = "VISITOR";
    stateCode = 1;
    alarmActive = false;

    noTone(BUZZER);
    sign.write(SIGN_UP);

  } else {

    state = "IDLE";
    stateCode = 0;
    alarmActive = false;

    noTone(BUZZER);
    sign.write(SIGN_DOWN);
  }

  // ==============================
  // SERIAL MONITOR
  // ==============================

  Serial.printf(
    "%s | Distance: %ld cm | Limit: %d cm | WiFi: %s | Blynk: %s\n",
    state,
    distance,
    limit,
    WiFi.status() == WL_CONNECTED ? "OK" : "OFF",
    Blynk.connected() ? "ONLINE" : "OFFLINE"
  );
}

// ==============================
// SETUP
// ==============================

void setup() {

  Serial.begin(115200);

  // Initialise hardware
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(PIR, INPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(BUZZER, OUTPUT);

  digitalWrite(BUZZER, LOW);

  sign.attach(SERVO_PIN, 500, 2400);
  sign.write(SIGN_DOWN);

  // Read initial potentiometer setting
  limit = map(
    analogRead(POT), 0, 1023, 10, 50
  );

  lastPotLimit = limit;

  // Start PIR warm-up
  pirStartTime = millis();

  Serial.println("Warming up PIR...");

  // Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, pass);

  Serial.println("Connecting to WiFi...");

  // Configure Blynk
  Blynk.config(BLYNK_AUTH_TOKEN);

  // Send sensor readings every 2 seconds
  timer.setInterval(2000L, sendSensorData);

  Serial.println("Museum Exhibit Guard started");
}

// ==============================
// MAIN LOOP
// ==============================

void loop() {

  maintainConnection();

  timer.run();

  // Update hardware every 150 milliseconds
  if (millis() - lastSensorRead >= 150) {

    lastSensorRead = millis();

    updateHardware();
  }
}
