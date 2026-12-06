
#include "HX711.h"
#include <WiFiS3.h>
#include <math.h>
#include <time.h>

// ======================================
// Wi-Fi 설정
// ======================================
char ssid[] = "iptime_skt";
char pass[] = "123456789";

// ======================================
// Firebase 설정
// ======================================
const char* FIREBASE_HOST =
  "team-26-rock-default-rtdb.firebaseio.com";
const int FIREBASE_PORT = 443;

// ======================================
// 센서 핀 설정
// ======================================
const int DT_PIN = 5;
const int SCK_PIN = 2;
const int REED_PIN = 10;

HX711 scale;
WiFiSSLClient client;

// ★ 무게 보정계수 변경
float calibrationFactor = 3.15;

// 영점 조절: 3초 대기 후 50회 측정 평균
const unsigned long TARE_WAIT_TIME = 3000UL;
const byte TARE_SAMPLES = 50;

// ======================================
// 시간 설정
// ======================================
unsigned long lastPrint = 0;
unsigned long lastWiFiCheck = 0;
unsigned long lastFirebaseSend = 0;

const unsigned long PRINT_INTERVAL = 500;
const unsigned long WIFI_INTERVAL = 10000;

// ======================================
// 이벤트 설정
// ======================================

// 실제 무게 변화 기준: ±100g
const float WEIGHT_THRESHOLD = 100.0;

// ★ 100g 이상 변화가 15초간 유지
const unsigned long WEIGHT_STABLE_TIME = 15000UL;

// 뚜껑 센서 디바운스
const unsigned long LID_DEBOUNCE_TIME = 50;

// Firebase 전송 재시도 간격
const unsigned long FIREBASE_RETRY_INTERVAL = 5000;

// ======================================
// 센서 상태 변수
// ======================================
float weight = 0;
bool isOpened = false;
bool weightValid = false;

// 마지막으로 전송한 무게
float lastSentWeight = 0;
bool hasWeightReference = false;

// 뚜껑 상태
bool lastRawLid = false;
bool stableLid = false;
unsigned long lidChangeTime = 0;

// 이벤트 상태
bool lidEventPending = false;
bool weightEventPending = false;

// 무게 변화 시간
bool weightChangeStarted = false;
unsigned long weightChangeTime = 0;

// ======================================
// 한국 시간 설정
// ======================================
const unsigned long KST_OFFSET = 9UL * 3600UL;

unsigned long syncedEpoch = 0;
unsigned long syncedMillis = 0;

bool timeValid = false;

unsigned long lastTimeSyncAttempt = 0;
const unsigned long TIME_SYNC_INTERVAL = 3600000UL;

// ======================================
// Wi-Fi 연결 함수
// ======================================
void connectWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.println();
  Serial.println("Wi-Fi 연결 시도...");

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("Wi-Fi 모듈 인식 실패!");
    return;
  }

  WiFi.disconnect();
  delay(500);

  WiFi.begin(ssid, pass);

  unsigned long startTime = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - startTime < 15000UL) {

    delay(500);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println("Wi-Fi 연결 성공!");

    Serial.print("IP 주소: ");
    Serial.println(WiFi.localIP());

    Serial.print("RSSI: ");
    Serial.println(WiFi.RSSI());

  } else {

    Serial.print("Wi-Fi 연결 실패! 상태 코드: ");
    Serial.println(WiFi.status());
  }
}

// ======================================
// 한국 시간 동기화
// ======================================
bool syncKoreanTime() {

  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  Serial.println("시간 동기화 시도...");

  unsigned long epoch = WiFi.getTime();

  if (epoch < 1704067200UL) {

    Serial.println("시간 동기화 실패!");
    return false;
  }

  syncedEpoch = epoch;
  syncedMillis = millis();

  timeValid = true;

  Serial.println("한국 시간 동기화 성공!");

  return true;
}

// ======================================
// 한국 시간 문자열 생성
// ======================================
String getKoreanTime() {

  if (!timeValid) {
    return "";
  }

  unsigned long elapsedSeconds =
    (millis() - syncedMillis) / 1000UL;

  time_t koreanEpoch =
    (time_t)(syncedEpoch +
             elapsedSeconds +
             KST_OFFSET);

  struct tm* timeInfo = gmtime(&koreanEpoch);

  if (timeInfo == NULL) {
    return "";
  }

  char dateTime[25];

  strftime(
    dateTime,
    sizeof(dateTime),
    "%Y-%m-%d %H:%M:%S",
    timeInfo
  );

  return String(dateTime);
}

// ======================================
// Firebase 누적 저장 함수
// ======================================
bool sendFirebase() {

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println(
      "Firebase 전송 취소: Wi-Fi 미연결"
    );

    return false;
  }

  if (!timeValid) {
    syncKoreanTime();
  }

  if (!timeValid) {

    Serial.println(
      "Firebase 전송 보류: 시간 동기화 필요"
    );

    return false;
  }

  Serial.println();
  Serial.println("Firebase 전송 시도...");

  client.stop();

  if (!client.connect(FIREBASE_HOST, FIREBASE_PORT)) {

    Serial.println("Firebase HTTPS 연결 실패!");

    client.stop();
    return false;
  }

  // JSON 데이터 생성
  String json = "{";

  json += "\"reed_switch\":\"";
  json += (isOpened ? "OPEN" : "CLOSED");
  json += "\",";

  // ★ 보정된 무게(g) 전송
  json += "\"weight_g\":";

  if (weightValid) {
    json += String(weight, 2);
  } else {
    json += "null";
  }

  json += ",";

  json += "\"timestamp\":\"";
  json += getKoreanTime();
  json += "\"";

  json += "}";

  Serial.print("전송 데이터: ");
  Serial.println(json);

  // POST 방식: 데이터 누적 저장
  client.println(
    "POST /sensor_events.json HTTP/1.1"
  );

  client.print("Host: ");
  client.println(FIREBASE_HOST);

  client.println("User-Agent: ArduinoUNO-R4");
  client.println("Content-Type: application/json");

  client.print("Content-Length: ");
  client.println(json.length());

  client.println("Connection: close");
  client.println();

  client.print(json);

  // Firebase 응답 대기
  unsigned long timeout = millis();

  while (!client.available() &&
         client.connected() &&
         millis() - timeout < 5000UL) {

    delay(10);
  }

  bool success = false;

  if (client.available()) {

    String statusLine =
      client.readStringUntil('\n');

    statusLine.trim();

    Serial.print("Firebase 응답: ");
    Serial.println(statusLine);

    if (statusLine.indexOf(" 200 ") >= 0 ||
        statusLine.indexOf(" 201 ") >= 0) {

      success = true;

      Serial.println(
        "Firebase 누적 저장 성공!"
      );

    } else {

      Serial.println("Firebase 전송 실패!");
    }

    unsigned long responseStart = millis();

    while (client.connected() ||
           client.available()) {

      while (client.available()) {

        Serial.write(client.read());
        responseStart = millis();
      }

      if (millis() - responseStart > 1000UL) {
        break;
      }
    }

    Serial.println();

  } else {

    Serial.println("Firebase 응답 시간 초과!");
  }

  client.stop();

  return success;
}

// ======================================
// 뚜껑 열림 / 닫힘 이벤트
// ======================================
void checkLidEvent() {

  bool currentLid =
    (digitalRead(REED_PIN) != LOW);

  if (currentLid != lastRawLid) {

    lastRawLid = currentLid;
    lidChangeTime = millis();
  }

  if (millis() - lidChangeTime >=
        LID_DEBOUNCE_TIME &&
      currentLid != stableLid) {

    stableLid = currentLid;
    isOpened = stableLid;

    lidEventPending = true;

    if (isOpened) {

      Serial.println(
        "이벤트: 뚜껑 열림!"
      );

    } else {

      Serial.println(
        "이벤트: 뚜껑 닫힘!"
      );
    }
  }
}

// ======================================
// 무게 변화 이벤트
// ±100g 변화가 15초간 유지되면 전송
// ======================================
void checkWeightEvent() {

  if (!weightValid || !hasWeightReference) {
    return;
  }

  // 증가와 감소 모두 감지
  float difference =
    fabs(weight - lastSentWeight);

  if (difference >= WEIGHT_THRESHOLD) {

    if (!weightChangeStarted) {

      weightChangeStarted = true;
      weightChangeTime = millis();

      Serial.println(
        "100g 이상 무게 변화 감지!"
      );

      Serial.println(
        "15초 유지 확인 시작..."
      );
    }

    // ★ 15초 이상 유지되면 전송 예약
    if (millis() - weightChangeTime >=
        WEIGHT_STABLE_TIME) {

      weightEventPending = true;
    }

  } else {

    weightChangeStarted = false;
    weightEventPending = false;
  }
}

// ======================================
// 영점 조절: 3초 대기 후 50회 평균
// ======================================
bool zeroCalibration() {
  Serial.println("영점 조절: 3초 동안 측정하지 않고 대기...");
  delay(TARE_WAIT_TIME);

  if (!scale.wait_ready_timeout(3000)) {
    Serial.println("HX711 연결 확인 필요: 영점 조절 실패");
    return false;
  }

  Serial.println("50회 측정으로 영점 조절 중...");
  scale.tare(TARE_SAMPLES);
  Serial.println("영점 조절 완료!");
  return true;
}

// ======================================
// 초기 설정
// ======================================
void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("========================");
  Serial.println("스마트 도시락 시스템 시작");
  Serial.println("========================");

  pinMode(REED_PIN, INPUT_PULLUP);

  scale.begin(DT_PIN, SCK_PIN);

  // ★ 보정계수 88.5 적용
  scale.set_scale(calibrationFactor);

  // 시작 시 3초 대기 후 50회 평균으로 영점 조절
  zeroCalibration();

  // 초기 뚜껑 상태
  stableLid =
    (digitalRead(REED_PIN) != LOW);

  lastRawLid = stableLid;
  isOpened = stableLid;

  // Wi-Fi 연결
  connectWiFi();

  // 한국 시간 동기화
  if (WiFi.status() == WL_CONNECTED) {
    syncKoreanTime();
  }

  Serial.println("초기 설정 완료!");
}

// ======================================
// 반복 실행
// ======================================
void loop() {

  // ------------------------------------
  // 시리얼 영점 조정
  // ------------------------------------
  if (Serial.available()) {

    char cmd = Serial.read();

    if (cmd == 't' || cmd == 'T') {

      Serial.println("영점 재조정 중...");

      if (zeroCalibration()) {
        hasWeightReference = false;
        weightChangeStarted = false;
        weightEventPending = false;
      }
    }
  }

  // ------------------------------------
  // 뚜껑 이벤트 감지
  // ------------------------------------
  checkLidEvent();

  // ------------------------------------
  // 무게 측정
  // ------------------------------------
  if (millis() - lastPrint >= PRINT_INTERVAL) {

    lastPrint = millis();

    Serial.print("뚜껑: ");
    Serial.print(isOpened ? "열림" : "닫힘");

    if (scale.is_ready()) {

      // ★ 보정된 g 단위 측정
      weight = scale.get_units(3);

      weightValid = true;

      Serial.print(" | 무게: ");
      Serial.print(weight, 2);
      Serial.println(" g");

      // 최초 기준 무게 저장
      if (!hasWeightReference) {

        lastSentWeight = weight;
        hasWeightReference = true;

        Serial.print("초기 기준 무게: ");
        Serial.print(lastSentWeight, 2);
        Serial.println(" g");
      }

      // 무게 변화 확인
      checkWeightEvent();

    } else {

      weightValid = false;

      Serial.println(
        " | HX711 읽기 실패"
      );
    }
  }

  // ------------------------------------
  // Wi-Fi 자동 재연결
  // ------------------------------------
  if (millis() - lastWiFiCheck >=
      WIFI_INTERVAL) {

    lastWiFiCheck = millis();

    if (WiFi.status() != WL_CONNECTED) {

      Serial.println("Wi-Fi 연결 끊김!");

      connectWiFi();
    }
  }

  // ------------------------------------
  // 한국 시간 동기화
  // ------------------------------------
  if (WiFi.status() == WL_CONNECTED) {

    if (!timeValid ||
        millis() - lastTimeSyncAttempt >=
          TIME_SYNC_INTERVAL) {

      lastTimeSyncAttempt = millis();

      syncKoreanTime();
    }
  }

  // ------------------------------------
  // Firebase 이벤트 전송
  // ------------------------------------
  if ((lidEventPending || weightEventPending) &&
      millis() - lastFirebaseSend >=
        FIREBASE_RETRY_INTERVAL) {

    lastFirebaseSend = millis();

    if (sendFirebase()) {

      // 성공적으로 저장된 무게를
      // 새로운 기준 무게로 설정
      if (weightValid) {

        lastSentWeight = weight;
        hasWeightReference = true;
      }

      lidEventPending = false;
      weightEventPending = false;
      weightChangeStarted = false;

      Serial.println(
        "Firebase 이벤트 누적 저장 완료!"
      );

    } else {

      Serial.println(
        "전송 실패: 5초 후 재시도"
      );
    }
  }
}
