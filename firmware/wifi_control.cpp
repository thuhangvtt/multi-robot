#include "wifi_control.h"
#include "config.h"
#include "imu.h"
#include "motor.h"
#include "robot_control.h"
#include "servo_control.h"
#include <Arduino.h>
#include <WiFi.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

namespace {
WiFiServer httpServer(80, 4);
WiFiClient activeClient;
bool serverReady = false;
uint32_t lastWifiCheck = 0;
uint32_t lastClientActivity = 0;

constexpr uint32_t CLIENT_IDLE_TIMEOUT_MS = 5000;
constexpr uint32_t HEADER_READ_TIMEOUT_MS = 120;
constexpr uint32_t BODY_READ_TIMEOUT_MS = 80;
constexpr size_t MAX_HTTP_HEADER_BYTES = 768;
constexpr size_t MAX_HTTP_BODY_BYTES = 256;
constexpr int MAX_FORM_PARAMS = 12;

struct FormParam {
  char key[20];
  char value[32];
};

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

void urlDecodeInto(const char* src, size_t srcLen, char* dst, size_t dstSize) {
  size_t di = 0;
  for (size_t i = 0; i < srcLen && di + 1 < dstSize; ++i) {
    if (src[i] == '+') {
      dst[di++] = ' ';
    } else if (src[i] == '%' && i + 2 < srcLen) {
      int hi = hexDigit(src[i + 1]);
      int lo = hexDigit(src[i + 2]);
      if (hi >= 0 && lo >= 0) {
        dst[di++] = (char)((hi << 4) | lo);
        i += 2;
      } else {
        dst[di++] = src[i];
      }
    } else {
      dst[di++] = src[i];
    }
  }
  dst[di] = '\0';
}

void appendFormPairs(const char* src, FormParam* params, int& count) {
  if (!src || !*src) return;
  const char* cur = src;
  while (*cur && count < MAX_FORM_PARAMS) {
    const char* amp = strchr(cur, '&');
    size_t segLen = amp ? (size_t)(amp - cur) : strlen(cur);
    if (segLen > 0) {
      const char* eq = (const char*)memchr(cur, '=', segLen);
      if (eq) {
        size_t kLen = (size_t)(eq - cur);
        size_t vLen = segLen - kLen - 1;
        urlDecodeInto(cur, kLen, params[count].key, sizeof(params[count].key));
        urlDecodeInto(eq + 1, vLen, params[count].value, sizeof(params[count].value));
        count++;
      }
    }
    if (!amp) break;
    cur = amp + 1;
  }
}

const char* findParam(const FormParam* params, int count, const char* key) {
  for (int i = 0; i < count; ++i) {
    if (strcmp(params[i].key, key) == 0) {
      return params[i].value;
    }
  }
  return nullptr;
}

bool parseStrictInt(const char* text, int& value) {
  if (!text || !*text) return false;
  size_t len = strlen(text);
  if (len == 0 || len > 11) return false;
  bool negative = (text[0] == '-');
  size_t start = negative ? 1 : 0;
  if (start == len) return false;
  int64_t number = 0;
  for (size_t i = start; i < len; ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    number = number * 10 + (text[i] - '0');
    if (number > 2147483647LL) return false;
  }
  value = (int)(negative ? -number : number);
  return true;
}

bool readCommandInt(const FormParam* params, int count, const char* key, int& value) {
  const char* text = findParam(params, count, key);
  return text ? parseStrictInt(text, value) : false;
}

bool startsWithIgnoreCase(const char* s, const char* prefix) {
  while (*prefix) {
    if (tolower((unsigned char)*s) != tolower((unsigned char)*prefix)) return false;
    ++s;
    ++prefix;
  }
  return true;
}

bool containsIgnoreCase(const char* haystack, const char* needle) {
  size_t nLen = strlen(needle);
  if (nLen == 0) return true;
  for (const char* p = haystack; *p; ++p) {
    if (startsWithIgnoreCase(p, needle)) return true;
  }
  return false;
}

void sendHttpResponse(WiFiClient& client, int code, const char* contentType,
                      const char* body, size_t bodyLen, bool keepAlive) {
  const char* statusText =
      (code == 200) ? "OK" :
      (code == 400) ? "Bad Request" :
      (code == 404) ? "Not Found" :
      (code == 503) ? "Service Unavailable" : "Error";

  char txBuf[768];
  int hdrLen = snprintf(
      txBuf, sizeof(txBuf),
      "HTTP/1.1 %d %s\r\n"
      "Content-Type: %s\r\n"
      "Content-Length: %u\r\n"
      "Connection: %s\r\n"
      "%s\r\n",
      code, statusText, contentType, (unsigned)bodyLen,
      keepAlive ? "keep-alive" : "close",
      keepAlive ? "Keep-Alive: timeout=5, max=10000\r\n" : "");

  if (hdrLen <= 0 || (size_t)hdrLen >= sizeof(txBuf)) {
    return;
  }
  if ((size_t)hdrLen + bodyLen <= sizeof(txBuf)) {
    if (bodyLen > 0) {
      memcpy(txBuf + hdrLen, body, bodyLen);
    }
    client.write((const uint8_t*)txBuf, (size_t)hdrLen + bodyLen);
  } else {
    client.write((const uint8_t*)txBuf, (size_t)hdrLen);
    if (bodyLen > 0) {
      client.write((const uint8_t*)body, bodyLen);
    }
  }
}

void sendText(WiFiClient& client, int code, const char* text, bool keepAlive) {
  sendHttpResponse(client, code, "text/plain", text, strlen(text), keepAlive);
}

void handleCommandParams(WiFiClient& client, const FormParam* params, int count, bool keepAlive) {
  int action = 0, angleA = 0, angleB = 0, stabilizer = 0;
  const bool hasAction = findParam(params, count, "action") != nullptr;
  const bool hasServoA = findParam(params, count, "servo_a") != nullptr;
  const bool hasServoB = findParam(params, count, "servo_b") != nullptr;
  const bool hasStabilizer = findParam(params, count, "stabilizer") != nullptr;
  const bool angles = hasServoA || hasServoB;
  const bool commonOk =
      (!hasAction || (readCommandInt(params, count, "action", action) && action >= 0 && action <= 2)) &&
      (!angles || (readCommandInt(params, count, "servo_a", angleA) &&
                   readCommandInt(params, count, "servo_b", angleB) &&
                   angleA >= 0 && angleA <= 180 && angleB >= 0 && angleB <= 180)) &&
      (!hasStabilizer || (readCommandInt(params, count, "stabilizer", stabilizer) &&
                          stabilizer >= 0 && stabilizer <= 1));
  if (!commonOk) {
    sendText(client, 400, "Invalid action/servo/stabilizer argument", keepAlive);
    return;
  }

  const char* zeroYawVal = findParam(params, count, "zero_yaw");
  const bool zeroYaw = zeroYawVal && strcmp(zeroYawVal, "1") == 0;
  const bool hasV = findParam(params, count, "v") != nullptr;
  const bool hasW = findParam(params, count, "w") != nullptr;

  if (hasV || hasW) {
    int linV = 0, angW = 0;
    if ((hasV && !readCommandInt(params, count, "v", linV)) ||
        (hasW && !readCommandInt(params, count, "w", angW)) ||
        linV < -300 || linV > 300 || angW < -240 || angW > 240) {
      sendText(client, 400, "Expected v in -300..300 and w in -240..240", keepAlive);
      return;
    }
    if (drv8833IsFault()) {
      motorStop();
      sendText(client, 503, "Motor driver fault", keepAlive);
      return;
    }
    if (zeroYaw) imuResetYaw();
    if (hasStabilizer) motorSetStabilizer(stabilizer == 1);
    robotApplyVelocity((float)linV, (float)angW, action);
    if (angles) servoSetAngles(angleA, angleB);

    char reply[64];
    int n = snprintf(reply, sizeof(reply), "{\"ok\":1,\"yaw\":%.2f,\"gz\":%.1f}",
                     imuYawDegrees(), imuGyroZDegreesPerSecond());
    if (n > 0) {
      sendHttpResponse(client, 200, "application/json", reply, (size_t)n, keepAlive);
    }
    return;
  }

  int left = 0, right = 0;
  if (!readCommandInt(params, count, "l", left) ||
      !readCommandInt(params, count, "r", right) ||
      left < 50 || left > 130 || right < 50 || right > 130) {
    sendText(client, 400, "Expected l/r 50..130 or v/w velocity", keepAlive);
    return;
  }
  if (drv8833IsFault()) {
    motorStop();
    sendText(client, 503, "Motor driver fault", keepAlive);
    return;
  }
  if (zeroYaw) imuResetYaw();
  if (hasStabilizer) motorSetStabilizer(stabilizer == 1);
  robotApplyCommand(left, right, action);
  if (angles) servoSetAngles(angleA, angleB);
  sendText(client, 200, "OK", keepAlive);
}

void handleParrotPost(WiFiClient& client, const FormParam* params, int count, bool keepAlive) {
  const char* dtype = findParam(params, count, "dtype");
  int left = 0, right = 0, power = 0;
  if (dtype && strcmp(dtype, "speed") == 0 &&
      readCommandInt(params, count, "servo1", left) &&
      readCommandInt(params, count, "servo2", right) &&
      left >= 50 && left <= 130 && right >= 50 && right <= 130) {
    if (drv8833IsFault()) {
      motorStop();
      sendText(client, 503, "Motor driver fault", keepAlive);
      return;
    }
    robotApplyCommand(left, right, 0);
  } else if (dtype && strcmp(dtype, "pallet") == 0 &&
             readCommandInt(params, count, "power", power) &&
             (power == 0 || power == 1)) {
    servoSetPalletAction(power == 1 ? 1 : 2);
  } else {
    sendText(client, 400, "Invalid PARROT speed/pallet command", keepAlive);
    return;
  }
  sendText(client, 200, "OK", keepAlive);
}

void sendJsonStatus(WiFiClient& client, bool keepAlive) {
  const String ip = WIFI_USE_ACCESS_POINT ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  char body[384];
  int n = snprintf(
      body, sizeof(body),
      "{\"uptime_ms\":%lu,\"robotId\":%u,\"wifi\":\"%s\",\"ip\":\"%s\","
      "\"motorLeft\":%d,\"motorRight\":%d,\"lifted\":%d,\"angleA\":%d,\"angleB\":%d,"
      "\"fault\":%d,\"imuReady\":%d,\"yaw\":%.2f,\"gz\":%.2f,\"mode\":\"%s\",\"timedOut\":%s}",
      (unsigned long)millis(),
      (unsigned)ROBOT_ID,
      (WiFi.status() == WL_CONNECTED ? "connected" : "offline"),
      ip.c_str(),
      motorGetLeftSpeed(),
      motorGetRightSpeed(),
      servoIsLifted() ? 1 : 0,
      servoGetAngleA(),
      servoGetAngleB(),
      drv8833IsFault() ? 1 : 0,
      imuIsReady() ? 1 : 0,
      imuYawDegrees(),
      imuGyroZDegreesPerSecond(),
      motorIsVelocityMode() ? "vel" : "pwm",
      robotIsTimedOut() ? "true" : "false");
  if (n > 0) {
    sendHttpResponse(client, 200, "application/json", body, (size_t)n, keepAlive);
  }
}

bool processOneHttpRequest(WiFiClient& client) {
  char hdrBuf[MAX_HTTP_HEADER_BYTES];
  size_t hdrLen = 0;
  bool foundEnd = false;
  uint32_t startMs = millis();

  while (millis() - startMs < HEADER_READ_TIMEOUT_MS) {
    while (client.available() > 0) {
      int b = client.read();
      if (b < 0) break;
      if (hdrLen + 1 >= sizeof(hdrBuf)) {
        sendText(client, 400, "Header too large", false);
        return false;
      }
      hdrBuf[hdrLen++] = (char)b;
      if (hdrLen >= 4 &&
          hdrBuf[hdrLen - 4] == '\r' && hdrBuf[hdrLen - 3] == '\n' &&
          hdrBuf[hdrLen - 2] == '\r' && hdrBuf[hdrLen - 1] == '\n') {
        foundEnd = true;
        break;
      }
    }
    if (foundEnd || !client.connected()) break;
  }

  if (!foundEnd) {
    if (client.connected()) {
      sendText(client, 400, "Incomplete HTTP headers", false);
    }
    return false;
  }
  hdrBuf[hdrLen] = '\0';

  char* lineEnd = strstr(hdrBuf, "\r\n");
  if (!lineEnd) {
    sendText(client, 400, "Malformed request line", false);
    return false;
  }
  *lineEnd = '\0';

  char* sp1 = strchr(hdrBuf, ' ');
  char* sp2 = sp1 ? strchr(sp1 + 1, ' ') : nullptr;
  if (!sp1 || !sp2) {
    sendText(client, 400, "Malformed request line", false);
    return false;
  }
  *sp1 = '\0';
  *sp2 = '\0';

  const char* method = hdrBuf;
  char* uri = sp1 + 1;
  const char* version = sp2 + 1;
  bool isHttp11 = (strstr(version, "HTTP/1.1") != nullptr);
  bool keepAlive = isHttp11;
  int contentLength = 0;

  char* line = lineEnd + 2;
  while (line && *line) {
    char* next = strstr(line, "\r\n");
    if (next) *next = '\0';
    if (*line == '\0') break;
    if (startsWithIgnoreCase(line, "Content-Length:")) {
      contentLength = atoi(line + 15);
    } else if (startsWithIgnoreCase(line, "Connection:")) {
      const char* val = line + 11;
      if (containsIgnoreCase(val, "close")) {
        keepAlive = false;
      } else if (containsIgnoreCase(val, "keep-alive")) {
        keepAlive = true;
      }
    }
    line = next ? (next + 2) : nullptr;
  }

  if (contentLength < 0 || contentLength >= (int)MAX_HTTP_BODY_BYTES) {
    sendText(client, 400, "Invalid Content-Length", false);
    return false;
  }

  char bodyBuf[MAX_HTTP_BODY_BYTES];
  int bodyRead = 0;
  uint32_t bodyStart = millis();
  while (bodyRead < contentLength && (millis() - bodyStart < BODY_READ_TIMEOUT_MS)) {
    int avail = client.available();
    if (avail > 0) {
      int toRead = min(avail, contentLength - bodyRead);
      int n = client.readBytes((uint8_t*)(bodyBuf + bodyRead), (size_t)toRead);
      if (n > 0) bodyRead += n;
    } else if (!client.connected()) {
      break;
    }
  }
  if (bodyRead < contentLength) {
    sendText(client, 400, "Incomplete request body", false);
    return false;
  }
  bodyBuf[bodyRead] = '\0';

  char* qmark = strchr(uri, '?');
  const char* query = nullptr;
  if (qmark) {
    *qmark = '\0';
    query = qmark + 1;
  }

  FormParam params[MAX_FORM_PARAMS];
  int paramCount = 0;
  appendFormPairs(query, params, paramCount);
  appendFormPairs(bodyBuf, params, paramCount);

  if (strcmp(method, "GET") == 0 && strcmp(uri, "/") == 0) {
    sendText(client, 200, "PARROT Robot OK", keepAlive);
  } else if (strcmp(method, "POST") == 0 && strcmp(uri, "/") == 0) {
    handleParrotPost(client, params, paramCount, keepAlive);
  } else if ((strcmp(method, "POST") == 0 || strcmp(method, "GET") == 0) &&
             strcmp(uri, "/cmd") == 0) {
    handleCommandParams(client, params, paramCount, keepAlive);
  } else if (strcmp(method, "GET") == 0 && strcmp(uri, "/status") == 0) {
    sendJsonStatus(client, keepAlive);
  } else if (strcmp(method, "GET") == 0 && strcmp(uri, "/stop") == 0) {
    robotStop();
    sendText(client, 200, "STOPPED", keepAlive);
  } else {
    sendText(client, 404, "Not Found", keepAlive);
  }

  return keepAlive;
}
}  // namespace

void wifiControlInit() {
  char hostname[24];
  snprintf(hostname, sizeof(hostname), "robot-%u", ROBOT_ID);

  if (WIFI_USE_ACCESS_POINT) {
    char apSsid[24];
    snprintf(apSsid, sizeof(apSsid), "Robot-%u", ROBOT_ID);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(apSsid, WIFI_AP_PASSWORD)) {
      Serial.println("[Wi-Fi] ERROR: Không thể khởi tạo Access Point!");
      robotSetLedRed(true);
      return;
    }
    Serial.print("[Wi-Fi] AP Sẵn sàng: ");
    Serial.print(apSsid);
    Serial.print(" - IP: ");
    Serial.println(WiFi.softAPIP());
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setHostname(hostname);

    auto connectWithTimeout = [](const char *ssid, const char *pass, uint32_t timeoutMs) -> bool {
      WiFi.begin(ssid, pass);
      Serial.print("[Wi-Fi] Đang kết nối tới '");
      Serial.print(ssid);
      Serial.print("'");
      uint32_t deadline = millis() + timeoutMs;
      while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
        delay(300);
        Serial.print(".");
        digitalWrite(LED_RED_PIN, !digitalRead(LED_RED_PIN));
      }
      Serial.println();
      return WiFi.status() == WL_CONNECTED;
    };

    bool connected = connectWithTimeout(WIFI_SSID, WIFI_PASSWORD, 12000);

    if (!connected) {
      Serial.println("[Wi-Fi] THẤT BẠI: Quá thời gian kết nối!");
      robotSetLedRed(true);
      return;
    }

    if (USE_STATIC_IP) {
      IPAddress gw = WiFi.gatewayIP();
      IPAddress sub = WiFi.subnetMask();
      if (gw[0] != 0) {
        IPAddress desiredIp(gw[0], gw[1], gw[2], 100 + ROBOT_ID);
        if (WiFi.localIP() != desiredIp) {
          if (!WiFi.config(desiredIp, gw, sub, gw)) {
            Serial.println("[Wi-Fi] Cảnh báo: Cấu hình Static IP thất bại, giữ DHCP");
          }
        }
      }
    }

    WiFi.setSleep(false);
    robotSetLedRed(false);
    robotSetLedBlue(true);

    Serial.print("[Wi-Fi] KẾT NỐI THÀNH CÔNG! Robot ID: ");
    Serial.print(ROBOT_ID);
    Serial.print(" | IP: ");
    Serial.println(WiFi.localIP());
  }

  httpServer.begin(80, 4);
  httpServer.setNoDelay(true);
  serverReady = true;
  Serial.println("[HTTP Server] Sẵn sàng lắng nghe Keep-Alive + TCP_NODELAY trên cổng 80 (/cmd)");
}

void wifiControlTask() {
  if (serverReady) {
    if (!activeClient || !activeClient.connected()) {
      if (activeClient) activeClient.stop();
      WiFiClient incoming = httpServer.available();
      if (incoming) {
        activeClient = incoming;
        activeClient.setNoDelay(true);
        activeClient.setTimeout(50);
        lastClientActivity = millis();
      }
    } else if (!activeClient.available() && httpServer.hasClient()) {
      activeClient.stop();
      activeClient = httpServer.available();
      if (activeClient) {
        activeClient.setNoDelay(true);
        activeClient.setTimeout(50);
        lastClientActivity = millis();
      }
    }

    if (activeClient && activeClient.connected()) {
      if (activeClient.available()) {
        lastClientActivity = millis();
        if (!processOneHttpRequest(activeClient)) {
          activeClient.stop();
        }
      } else if (millis() - lastClientActivity > CLIENT_IDLE_TIMEOUT_MS) {
        activeClient.stop();
      }
    }
  }

  const uint32_t now = millis();
  if (!WIFI_USE_ACCESS_POINT && now - lastWifiCheck > 3000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      robotSetLedRed(true);
      robotSetLedBlue(false);
      WiFi.reconnect();
      WiFi.setSleep(false);
    } else {
      robotSetLedRed(robotIsTimedOut());
    }
  }
}
