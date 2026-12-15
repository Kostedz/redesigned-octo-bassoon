#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>

#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

#include <string.h>
#include <stdlib.h>

const uint8_t CHANNEL = 1;

const char* SERVICE_UUID =
  "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
const char* CHARACTERISTIC_UUID =
  "beb5483e-36e1-4688-b7f5-ea07361b26a8";
const char* SCORE_CHARACTERISTIC_UUID =
  "cba1d466-344c-4be3-ab3f-189f80dd7518";
const char* HEALTH_CHARACTERISTIC_UUID =
  "b4c5d6e7-1234-4abc-8def-0123456789ab";

// Four-digit display connections — unchanged from your display code.
const int digitPins[] = {14, 13, 18, 27};
const int segmentPins[] = {2, 19, 33, 25, 26, 4, 32};

// Health LED connections. D5 is GPIO 5 on the ESP32.
const int healthPins[] = {5, 21, 22, 23};

// Common cathode: false
// Common anode: true
const bool COMMON_ANODE = true;

// Segment order: A B C D E F G
const byte numbers[10][7] = {
  {1,1,1,1,1,1,0}, // 0
  {0,1,1,0,0,0,0}, // 1
  {1,1,0,1,1,0,1}, // 2
  {1,1,1,1,0,0,1}, // 3
  {0,1,1,0,0,1,1}, // 4
  {1,0,1,1,0,1,1}, // 5
  {1,0,1,1,1,1,1}, // 6
  {1,1,1,0,0,0,0}, // 7
  {1,1,1,1,1,1,1}, // 8
  {1,1,1,1,0,1,1}  // 9
};

// -2 means blank; scores are displayed right-aligned.
int displayChars[4] = {-2, -2, -2, 0};

struct __attribute__((packed)) TiltMessage {
  int16_t rollCentiDeg;
  int16_t pitchCentiDeg;
  uint8_t firePressed;
};

static_assert(sizeof(TiltMessage) == 5, "Unexpected packet size");

BLEServer* bleServer = nullptr;
BLECharacteristic* sensorCharacteristic = nullptr;
BLECharacteristic* scoreCharacteristic = nullptr;
BLECharacteristic* healthCharacteristic = nullptr;
bool bleConnected = false;

// Protect data shared between ESP-NOW callback and loop().
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
TiltMessage latestTilt = {0, 0, 0};
bool haveTilt = false;

// Protect score data shared between BLE callback and loop().
portMUX_TYPE scoreMux = portMUX_INITIALIZER_UNLOCKED;
int latestScore = 0;
bool scoreUpdated = false;

// Protect health data shared between BLE callback and loop().
portMUX_TYPE healthMux = portMUX_INITIALIZER_UNLOCKED;
int latestHealth = 4;
bool healthUpdated = true;

void clearDisplay() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(digitPins[i], COMMON_ANODE ? LOW : HIGH);
  }
}

void displayCharacter(int character, int position) {
  clearDisplay();

  for (int i = 0; i < 7; i++) {
    bool segmentOn = false;

    if (character >= 0 && character <= 9) {
      segmentOn = numbers[character][i];
    }

    digitalWrite(
      segmentPins[i],
      COMMON_ANODE ? !segmentOn : segmentOn
    );
  }

  digitalWrite(
    digitPins[position],
    COMMON_ANODE ? HIGH : LOW
  );
}

void setScoreDigits(int score) {
  score = constrain(score, 0, 9999);

  displayChars[0] = score >= 1000 ? (score / 1000) % 10 : -2;
  displayChars[1] = score >= 100  ? (score / 100) % 10  : -2;
  displayChars[2] = score >= 10   ? (score / 10) % 10   : -2;
  displayChars[3] = score % 10;
}

void refreshScoreDisplay() {
  static int position = 0;
  static unsigned long lastRefreshUs = 0;

  unsigned long nowUs = micros();
  if (nowUs - lastRefreshUs < 2000) return;
  lastRefreshUs = nowUs;

  displayCharacter(displayChars[position], position);
  position = (position + 1) % 4;
}

void setHealthLeds(int health) {
  health = constrain(health, 0, 4);

  for (int i = 0; i < 4; i++) {
    digitalWrite(healthPins[i], i < health ? HIGH : LOW);
  }
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    bleConnected = true;
  }

  void onDisconnect(BLEServer* server) override {
    bleConnected = false;
    server->getAdvertising()->start();
  }
};

class ScoreCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    String value = characteristic->getValue();
    value.trim();

    if (value.length() == 0 || value.length() >= 12) return;

    char* end = nullptr;
    long parsedScore = strtol(value.c_str(), &end, 10);

    if (end == value.c_str() || *end != '\0' || parsedScore < 0) return;

    int safeScore = static_cast<int>(
      parsedScore > 9999 ? 9999 : parsedScore
    );

    portENTER_CRITICAL(&scoreMux);
    latestScore = safeScore;
    scoreUpdated = true;
    portEXIT_CRITICAL(&scoreMux);
  }
};

class HealthCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    String value = characteristic->getValue();
    value.trim();

    if (value.length() == 0 || value.length() >= 12) return;

    char* end = nullptr;
    long parsedHealth = strtol(value.c_str(), &end, 10);

    if (end == value.c_str() || *end != '\0') return;

    int safeHealth = constrain(static_cast<int>(parsedHealth), 0, 4);

    portENTER_CRITICAL(&healthMux);
    latestHealth = safeHealth;
    healthUpdated = true;
    portEXIT_CRITICAL(&healthMux);
  }
};

void onReceive(
  const esp_now_recv_info_t* info,
  const uint8_t* data,
  int len
) {
  if (len != sizeof(TiltMessage)) return;

  TiltMessage incoming;
  memcpy(&incoming, data, sizeof(incoming));

  portENTER_CRITICAL(&dataMux);
  latestTilt = incoming;
  haveTilt = true;
  portEXIT_CRITICAL(&dataMux);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Initialize the four-digit score display.
  for (int i = 0; i < 4; i++) {
    pinMode(digitPins[i], OUTPUT);
  }
  for (int i = 0; i < 7; i++) {
    pinMode(segmentPins[i], OUTPUT);
  }

  clearDisplay();
  setScoreDigits(0);

  // Initialize the four health LEDs.
  for (int i = 0; i < 4; i++) {
    pinMode(healthPins[i], OUTPUT);
  }
  setHealthLeds(4);

  // Initialize Wi-Fi in station mode for ESP-NOW.
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_err_t channelResult =
    esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (channelResult != ESP_OK) {
    Serial.printf(
      "Channel setup failed: %s\n",
      esp_err_to_name(channelResult)
    );
  }

  uint8_t mac[6];
  if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
    Serial.printf(
      "ESP32 station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );
    Serial.println("Copy that MAC into receiverMac on the ESP8266.");
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  if (esp_now_register_recv_cb(onReceive) != ESP_OK) {
    Serial.println("Could not register ESP-NOW receive callback");
    return;
  }

  Serial.println("ESP-NOW receiver ready on channel 1");

  // Start BLE.
  BLEDevice::init("GyroController");

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  BLEService* service = bleServer->createService(SERVICE_UUID);

  // ESP32 sends gyro values to the web game.
  sensorCharacteristic = service->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  sensorCharacteristic->addDescriptor(new BLE2902());

  // Web game writes the score to the ESP32.
  scoreCharacteristic = service->createCharacteristic(
    SCORE_CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_WRITE
  );
  scoreCharacteristic->setCallbacks(new ScoreCallbacks());

  // Web game writes current health (0–4) to the ESP32.
  healthCharacteristic = service->createCharacteristic(
    HEALTH_CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_WRITE
  );
  healthCharacteristic->setCallbacks(new HealthCallbacks());

  service->start();

  BLEAdvertising* advertising = bleServer->getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->start();

  Serial.println("BLE advertising as GyroController");
}

void loop() {
  // Refresh the multiplexed display continuously.
  refreshScoreDisplay();

  // Apply any newly received score.
  int scoreToDisplay = 0;
  bool newScore = false;

  portENTER_CRITICAL(&scoreMux);
  if (scoreUpdated) {
    scoreToDisplay = latestScore;
    scoreUpdated = false;
    newScore = true;
  }
  portEXIT_CRITICAL(&scoreMux);

  if (newScore) {
    setScoreDigits(scoreToDisplay);
  }

  // Apply any newly received health value to the four LEDs.
  int healthToDisplay = 0;
  bool newHealth = false;

  portENTER_CRITICAL(&healthMux);
  if (healthUpdated) {
    healthToDisplay = latestHealth;
    healthUpdated = false;
    newHealth = true;
  }
  portEXIT_CRITICAL(&healthMux);

  if (newHealth) {
    setHealthLeds(healthToDisplay);
  }

  // Send gyro notifications to the game at up to 50 Hz.
  static unsigned long lastNotifyMs = 0;

  if (!bleConnected || millis() - lastNotifyMs < 20) {
    delay(1);
    return;
  }

  TiltMessage current;
  bool dataAvailable;

  portENTER_CRITICAL(&dataMux);
  current = latestTilt;
  dataAvailable = haveTilt;
  portEXIT_CRITICAL(&dataMux);

  if (!dataAvailable) {
    delay(1);
    return;
  }

  lastNotifyMs = millis();

  const float roll = current.rollCentiDeg / 100.0f;
  const float pitch = current.pitchCentiDeg / 100.0f;

  // Browser expects: roll,pitch,firePressed
  char message[32];
  snprintf(
    message,
    sizeof(message),
    "%.2f,%.2f,%u",
    roll,
    pitch,
    static_cast<unsigned>(current.firePressed)
  );

  sensorCharacteristic->setValue(
    reinterpret_cast<uint8_t*>(message),
    strlen(message)
  );
  sensorCharacteristic->notify();
}
