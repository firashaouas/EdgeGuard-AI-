#pragma once

struct Request {
  long id;
  int night, halt, cm, left, right;
};

struct Wheels {
  int left, right;
  const char* state;
};

inline Wheels drive(const Request& request, int cm, bool enabled, bool fresh) {
  if (!enabled) return {0, 0, "OFF"};
  if (!fresh) return {0, 0, "LINK"};
  if (!request.night) return {0, 0, "DOCK"};
  if (request.halt) return {0, 0, "ALERT"};
  if (cm < 0) return {0, 0, "SENSOR"};
  if (cm <= 24) return {0, 0, "NEAR"};
  if (!request.left && !request.right) return {0, 0, "IDLE"};
  return {request.left, request.right, "PATROL"};
}
