// ESP32 = robot brain (simulated, no motors yet).
// Board: "ESP32 Dev Module" (normal esp32 package).
//
// The laptop (flag_detector.py) sends single letters over USB:
//   Flag:   L / C / R = left / centre / right, G = close enough to grab, 0 = no flag
//   Stick:  f / b / l / r = forward / backward / left / right, s = released
//   Home:   < / ^ / > = home is left / ahead / right, H = arrived, x = not carrying
//   T = vibration test (button A on the controller)
//
// The ESP32 replies:
//   BUZZ ON    -> flag visible: keep vibrating (repeated, so it stops if the link is lost)
//   BUZZ OFF   -> flag gone: stop vibrating
//   BUZZ TEST  -> one short vibration
//   ROBOT ...  -> what the robot would do now
//
// Phone: connect to "FlagRobot" with a Bluetooth LE UART app (e.g. Bluefruit Connect).
// It gets "FLAG DETECTED" and "FLAG GONE" messages.
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

const int LED_PIN = 13;                 // optional LED, on while a flag is visible
const int BLUE_LED_PIN = 2;             // light on the board itself (most boards), same meaning
const unsigned long TIMEOUT_MS = 1000;  // stop if the laptop goes quiet
const unsigned long BUZZ_REPEAT_MS = 300;
const unsigned long BUZZ_HOLD_MS = 300;  // ignore very short detection dropouts

char flagState = '0', stickState = 's', homeState = 'x';
unsigned long lastFlag = 0, lastStick = 0, lastHome = 0;
bool buzzing = false;
unsigned long lastSeen = 0, lastBuzz = 0;
String lastDrive;
unsigned long lastReport = 0;

// ---------- phone (Nordic UART: the usual "text over Bluetooth LE" service) ----------
#define UART_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLECharacteristic *phoneTx = nullptr;
volatile bool phoneConnected = false;
bool phoneWasConnected = false;

class PhoneCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { phoneConnected = true; }
  void onDisconnect(BLEServer *) override { phoneConnected = false; }
};

void setupPhone() {
  BLEDevice::init("FlagRobot");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new PhoneCallbacks());
  BLEService *uart = server->createService(UART_SERVICE);
  phoneTx = uart->createCharacteristic(UART_TX, BLECharacteristic::PROPERTY_NOTIFY);
  phoneTx->addDescriptor(new BLE2902());
  // UART apps expect this one to exist; anything the phone sends is ignored
  uart->createCharacteristic(UART_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  uart->start();
  BLEDevice::getAdvertising()->addServiceUUID(UART_SERVICE);
  BLEDevice::getAdvertising()->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void tellPhone(const char *message) {  // keep messages under 20 characters
  if (!phoneConnected) return;
  phoneTx->setValue((uint8_t *)message, strlen(message));
  phoneTx->notify();
}

void updatePhone() {
  if (phoneConnected == phoneWasConnected) return;
  phoneWasConnected = phoneConnected;
  Serial.println(phoneWasConnected ? "PHONE connected" : "PHONE disconnected");
  if (!phoneWasConnected) {
    delay(100);
    BLEDevice::startAdvertising();  // let the phone find us again
  }
}

// ---------- flag and driving ----------
void setFlag(char state) {
  flagState = state;
  digitalWrite(LED_PIN, state != '0');
  digitalWrite(BLUE_LED_PIN, state != '0');
}

// Vibrate for as long as the flag is visible, and message the phone on each change.
void updateBuzz() {
  unsigned long now = millis();
  if (flagState != '0') {
    lastSeen = now;
    if (!buzzing) tellPhone("FLAG DETECTED\n");
    if (!buzzing || now - lastBuzz >= BUZZ_REPEAT_MS) {
      buzzing = true;
      lastBuzz = now;
      Serial.println("BUZZ ON");
    }
  } else if (buzzing && now - lastSeen > BUZZ_HOLD_MS) {
    buzzing = false;
    Serial.println("BUZZ OFF");
    tellPhone("FLAG GONE\n");
  }
}

String driveCommand() {
  switch (stickState) {  // the stick wins over everything
    case 'f': return "MANUAL forward";
    case 'b': return "MANUAL backward";
    case 'l': return "MANUAL turn left";
    case 'r': return "MANUAL turn right";
  }
  switch (homeState) {  // carrying the flag: bring it home
    case '<': return "HOME turn left";
    case '^': return "HOME forward";
    case '>': return "HOME turn right";
    case 'H': return "HOME stop, delivered";
  }
  switch (flagState) {
    case 'L': return "AUTO turn left";
    case 'R': return "AUTO turn right";
    case 'C': return "AUTO forward";
    case 'G': return "AUTO stop and grab flag";
    default:  return "AUTO stop, searching";
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BLUE_LED_PIN, OUTPUT);
  setupPhone();
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (!c) continue;
    if (strchr("0LCRG", c)) { lastFlag = millis(); setFlag(c); }
    else if (strchr("fblrs", c)) { lastStick = millis(); stickState = c; }
    else if (strchr("<^>Hx", c)) { lastHome = millis(); homeState = c; }
    else if (c == 'T') Serial.println("BUZZ TEST");
  }
  if (flagState != '0' && millis() - lastFlag > TIMEOUT_MS) setFlag('0');
  if (stickState != 's' && millis() - lastStick > TIMEOUT_MS) stickState = 's';
  if (homeState != 'x' && millis() - lastHome > TIMEOUT_MS) homeState = 'x';
  updateBuzz();
  updatePhone();

  String drive = driveCommand();
  if (drive != lastDrive || millis() - lastReport > 500) {  // repeat so the laptop stays in step
    lastReport = millis();
    Serial.println("ROBOT " + drive);
    lastDrive = drive;
  }
  delay(5);
}
