#include <Wire.h>
#include <ESP8266WiFi.h>
#include <espnow.h>
#include <math.h>

#define BTN_PIN 2

const uint8_t CHANNEL = 1;

// Replace with the ESP32's station MAC printed by its sketch.
uint8_t receiverMac[] = {
  0x68, 0x09, 0x47, 0xB9, 0xF7, 0xAC
};

const uint8_t MPU_ADDR = 0x68;
bool lastButtonReading = HIGH;
bool stableButtonReading = HIGH;
unsigned long buttonChangedAt = 0;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 30;


// Sender and receiver must use this exact same structure.
struct __attribute__((packed)) TiltMessage {
  int16_t rollCentiDeg;
  int16_t pitchCentiDeg;
  uint8_t firePressed; // 1 = pressed, 0 = released
};


static_assert(sizeof(TiltMessage) == 5, "Unexpected packet size");

bool espNowReady = false;
unsigned long lastSendMs = 0;

bool readAccelerometer(int16_t& rawX, int16_t& rawY, int16_t& rawZ) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true) != 6) {
    return false;
  }

  auto readSigned16 = []() -> int16_t {
    uint8_t highByte = Wire.read();
    uint8_t lowByte = Wire.read();
    return (int16_t)((uint16_t(highByte) << 8) | lowByte);
  };

  rawX = readSigned16();
  rawY = readSigned16();
  rawZ = readSigned16();
  return true;
}

void setup() {
  Serial.begin(115200);

  pinMode(BTN_PIN, INPUT_PULLUP);
  // NodeMCU ESP8266 defaults: SDA = D2, SCL = D1.
  Wire.begin();

  // Wake the MPU-6050.
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    Serial.println("MPU-6050 not responding; check its wiring.");
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(CHANNEL);

  Serial.print("ESP8266 station MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != 0) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);

  if (esp_now_add_peer(
        receiverMac,
        ESP_NOW_ROLE_SLAVE,
        CHANNEL,
        nullptr,
        0
      ) != 0) {
    Serial.println("Could not add ESP32 peer; check receiver MAC/channel.");
    return;
  }

  espNowReady = true;
  Serial.println("ESP-NOW ready");
}

void loop() {
  if (!espNowReady || millis() - lastSendMs < 20) return;
  lastSendMs = millis();

  int16_t rawX, rawY, rawZ;
  if (!readAccelerometer(rawX, rawY, rawZ)) return;

  // MPU-6050 default accelerometer range: ±2g.
  const float accX = rawX / 16384.0f;
  const float accY = rawY / 16384.0f;
  const float accZ = rawZ / 16384.0f;

  const float roll =
    atan2f(accY, accZ) * 180.0f / PI;

  const float pitch =
    atan2f(-accX, sqrtf(accY * accY + accZ * accZ))
    * 180.0f / PI;

  bool buttonReading = digitalRead(BTN_PIN);

  if (buttonReading != lastButtonReading) {
    Serial.println(buttonReading);
    lastButtonReading = buttonReading;
    buttonChangedAt = millis();
  }

    
  if (millis() - buttonChangedAt >= BUTTON_DEBOUNCE_MS) {
    stableButtonReading = buttonReading;
  }

  TiltMessage message;
  message.rollCentiDeg = (int16_t)lroundf(roll * 100.0f);
  message.pitchCentiDeg = (int16_t)lroundf(pitch * 100.0f);
  message.firePressed = (stableButtonReading == LOW) ? 1 : 0;

  const int result = esp_now_send(
    receiverMac,
    (uint8_t*)&message,
    sizeof(message)
  );

  if (result != 0) {
    Serial.println("ESP-NOW send failed");
  }
}
