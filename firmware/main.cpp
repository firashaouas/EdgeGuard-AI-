#include <Arduino.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include "control.h"
#include "oled.h"

constexpr int TRIG = 17, ECHO = 16, ENABLE = 13;
constexpr int ENA = 25, IN1 = 26, IN2 = 27, ENB = 14, IN3 = 32, IN4 = 33;
bool screenOk = false, received = false;
Request request{};
unsigned long lastInput = 0, lastMeasure = 0, lastDraw = 0;
int sensorCm = -1;
char message[80];
size_t length = 0;
bool overflow = false;

void motor(int value, int pwm, int first, int second) {
  digitalWrite(first, value > 0);
  digitalWrite(second, value < 0);
  ledcWrite(pwm, abs(value) * 255 / 100);
}

int measure() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long duration = pulseIn(ECHO, HIGH, 26000);
  return duration ? int(duration / 58) : -1;
}

void setup() {
  Serial.begin(115200);
  pinMode(ENABLE, INPUT_PULLUP);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  for (int pin : {IN1, IN2, IN3, IN4}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, 1000, 8);
  ledcAttach(ENB, 1000, 8);
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
#else
  ledcSetup(0, 1000, 8);
  ledcSetup(1, 1000, 8);
  ledcAttachPin(ENA, 0);
  ledcAttachPin(ENB, 1);
  ledcWrite(0, 0);
  ledcWrite(1, 0);
#endif
  Wire.begin(21, 22, 400000);
  Wire.setTimeOut(10);
  screenOk = oledInit();
  if (screenOk) for (int row = 0; row < 8; ++row) oledLine(row, "");
}

void loop() {
  bool reply = false;
  for (int count = 0; count < 128 && Serial.available(); ++count) {
    char c = Serial.read();
    if (c == '\n') {
      message[length] = '\0';
      Request newRequest{};
      char extra;
      if (!overflow &&
          sscanf(message, "E,%ld,%d,%d,%d,%d,%d %c", &newRequest.id, &newRequest.night,
                 &newRequest.halt, &newRequest.cm, &newRequest.left, &newRequest.right, &extra) == 6 &&
          newRequest.id >= 0 && (newRequest.night == 0 || newRequest.night == 1) &&
          (newRequest.halt == 0 || newRequest.halt == 1) &&
          newRequest.cm >= -1 && newRequest.cm <= 500 &&
          newRequest.left >= -100 && newRequest.left <= 100 &&
          newRequest.right >= -100 && newRequest.right <= 100) {
        request = newRequest;
        received = reply = true;
        lastInput = millis();
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(message) - 1) {
      message[length++] = c;
    } else {
      overflow = true;
    }
  }
  if (millis() - lastMeasure >= 65) {
    lastMeasure = millis();
    sensorCm = measure();
  }
  int cm = sensorCm;
  int stopDistance = cm;
#ifdef EDGEGUARD_SIM
  if (cm >= 0 && request.cm >= 0) {
    cm = min(cm, request.cm);
  }
  // PyBullet checks the footprint during a pivot; the Wokwi sensor still stops both wheels.
  if (!request.left || request.left != -request.right) stopDistance = cm;
#endif
  Wheels wheels = drive(request, stopDistance, digitalRead(ENABLE) == LOW,
                        received && millis() - lastInput < 300);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  motor(wheels.left, ENA, IN1, IN2);
  motor(wheels.right, ENB, IN3, IN4);
#else
  motor(wheels.left, 0, IN1, IN2);
  motor(wheels.right, 1, IN3, IN4);
#endif
  if (reply) {
    Serial.printf("R,%ld,%d,%d,%d,%s\n", request.id, wheels.left, wheels.right, cm, wheels.state);
  }
  if (screenOk && millis() - lastDraw >= 220) {
    lastDraw = millis();
    char out[22];
    oledLine(0, "EDGEGUARD");
    oledLine(2, request.night ? "NUIT" : "JOUR");
    oledLine(3, wheels.state);
    snprintf(out, sizeof(out), "DIST: %d CM", cm);
    oledLine(5, out);
    snprintf(out, sizeof(out), "G:%d D:%d", wheels.left, wheels.right);
    oledLine(6, out);
  }
}
