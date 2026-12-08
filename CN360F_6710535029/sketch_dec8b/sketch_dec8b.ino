/*
 * CN360 Final Exam 1/2569 - Destination Dispatch Elevator Hall Unit (ESP32)
 * Student ID: 6710535029 (X=2, Y=9)
 * Parameters: R=cn360/6710535029, N=10, Fh=2, Tf=1s, Td=3s, Thb=1s, Toff=3s
 * Design: 2-Step Auth (AUTH -> DISPATCH), External Buttons (ISR + Debounce), Green/Red LED + Buzzer
 * // [AI-01] Firmware structured according to student's architecture design
 *
 * Libraries required (Arduino Library Manager):
 *   1. PubSubClient by Nick O'Leary
 *   2. ArduinoJson by Benoit Blanchon (v6 or v7)
 *
 * Wiring (active LOW buttons with internal pull-up -> connect button between GPIO and GND):
 *   - GPIO 4  : External Card Tap Button (ISR + Debounce -> taps card "ALL")
 *   - GPIO 5  : External Fire Alarm Button (ISR + Debounce -> triggers FIRE mode)
 *   - GPIO 0  : Onboard BOOT Button (backup Fire Alarm ISR)
 *   - GPIO 18 : Green LED (+ 220 ohm resistor to GND) -> Access Granted / Assigned
 *   - GPIO 19 : Red LED   (+ 220 ohm resistor to GND) -> Denied / Timeout / Offline / Fire
 *   - GPIO 15 : Buzzer    (to GND)                    -> Audio feedback
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

// ===================== USER CONFIGURATION =====================
// *** ลบรหัสผ่าน Wi-Fi ออกก่อนส่งงาน (เปลี่ยนเป็น "***") ***
const char* WIFI_SSID     = "realme C75";
const char* WIFI_PASS     = "111111111";
const char* MQTT_BROKER   = "10.227.230.160"; // IP ของเครื่อง PC ที่รัน Mosquitto
const int   MQTT_PORT     = 1883;
// ==============================================================

// Personal Parameters (6710535029: X=2, Y=9)
const char* STUDENT_ID    = "6710535029";
const char* TOPIC_ROOT    = "cn360/6710535029";
const int   N_FLOORS      = 10;
const int   HALL_FLOOR    = 2;
const unsigned long T_HB_MS          = 1000;  // 1s
const unsigned long T_OFF_MS         = 3000;  // 3s
const unsigned long FLOOR_TIMEOUT_MS = 10000; // 10s
const unsigned long RESP_TIMEOUT_MS  = 3000;  // 3s

// MQTT Topics
const char* TOPIC_REQ        = "cn360/6710535029/hall/2/req";
const char* TOPIC_RESP       = "cn360/6710535029/hall/2/resp";
const char* TOPIC_HALL_HB    = "cn360/6710535029/hall/2/hb";
const char* TOPIC_CENTRAL_HB = "cn360/6710535029/central/hb";
const char* TOPIC_SYS_MODE   = "cn360/6710535029/system/mode";
const char* TOPIC_EVENT      = "cn360/6710535029/event";
const char* MQTT_CLIENT_ID   = "6710535029-hall";

// GPIO Pins
const int PIN_BTN_CARD = 4;   // External button: Tap Card "ALL"
const int PIN_BTN_FIRE = 5;   // External button: Fire Alarm
const int PIN_BTN_BOOT = 0;   // Onboard BOOT button: Backup Fire Alarm
const int PIN_LED_GRN  = 18;  // Green LED (OK)
const int PIN_LED_RED  = 19;  // Red LED (Denied/Fault/Fire)
const int PIN_BUZZER   = 15;  // Buzzer

// State Machine (2-Step Auth -> Floor Select -> Dispatch)
// Must be declared BEFORE any function definitions for Arduino prototype generator
enum HallState {
  STATE_OFFLINE,
  STATE_WAIT_CARD,
  STATE_WAIT_AUTH_RESP,
  STATE_WAIT_FLOOR,
  STATE_WAIT_DISPATCH_RESP,
  STATE_FIRE
};

// Non-blocking LED & Buzzer feedback
enum FeedbackType { FB_NONE, FB_AUTH_OK, FB_ASSIGN_OK, FB_DENY };

// Interrupt & Debounce
const unsigned long DEBOUNCE_MS = 250;
volatile bool fireBtnFlag = false;
volatile bool cardBtnFlag = false;
volatile unsigned long lastFireIrqMs = 0;
volatile unsigned long lastCardIrqMs = 0;

void IRAM_ATTR isrFireButton() {
  unsigned long now = millis();
  if (now - lastFireIrqMs > DEBOUNCE_MS) {
    fireBtnFlag = true;
    lastFireIrqMs = now;
  }
}

void IRAM_ATTR isrCardButton() {
  unsigned long now = millis();
  if (now - lastCardIrqMs > DEBOUNCE_MS) {
    cardBtnFlag = true;
    lastCardIrqMs = now;
  }
}

HallState currentState = STATE_OFFLINE;
bool isFireMode = false;
bool centralOnline = false;
bool pendingFirePublish = false;

String activeCard = "";
uint32_t seqCounter = 0;
uint32_t pendingSeq = 0;
unsigned long floorSelectStartMs = 0;
unsigned long reqSentMs = 0;
unsigned long lastHbSentMs = 0;
unsigned long lastCentralHbMs = 0;
unsigned long lastMqttReconnectMs = 0;
unsigned long lastWifiReconnectMs = 0;
unsigned long lastCountdownPrintMs = 0;

FeedbackType fbType = FB_NONE;
unsigned long fbStartMs = 0;

String serialLine = "";

WiFiClient espClient;
PubSubClient mqtt(espClient);

// ===================== HELPER FUNCTIONS =====================

void printWelcomeBanner() {
  Serial.println("\n==================================================");
  Serial.println("  CN360 Destination Dispatch Elevator - Hall Unit");
  Serial.println("==================================================");
  Serial.printf("  Student ID : %s\n", STUDENT_ID);
  Serial.printf("  Topic Root : %s\n", TOPIC_ROOT);
  Serial.printf("  Building   : %d Floors (1..%d)\n", N_FLOORS, N_FLOORS);
  Serial.printf("  Hall Floor : Fh = %d\n", HALL_FLOOR);
  Serial.println("  Params     : Tf = 1s, Td = 3s, Thb = 1s, Toff = 3s");
  Serial.println("  Flow       : 2-Step (AUTH -> Select Floor -> DISPATCH)");
  Serial.println("==================================================");
  Serial.println("  Inputs:");
  Serial.println("    Card  : Press GPIO 4 button (ALL) or type ALL / STAFF / EXPIRED (1/2/3)");
  Serial.println("    Floor : Type 1..10 within 10s after card is authorized");
  Serial.println("    Fire  : Press GPIO 5 (or BOOT GPIO 0) or type FIRE");
  Serial.println("==================================================\n");
}

void triggerFeedback(FeedbackType type) {
  fbType = type;
  fbStartMs = millis();
  if (type == FB_AUTH_OK) {
    digitalWrite(PIN_LED_GRN, HIGH);
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_BUZZER, HIGH);
  } else if (type == FB_ASSIGN_OK) {
    digitalWrite(PIN_LED_GRN, HIGH);
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_BUZZER, HIGH);
  } else if (type == FB_DENY) {
    digitalWrite(PIN_LED_GRN, LOW);
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(PIN_BUZZER, HIGH);
  }
}

void updateFeedback() {
  // Keep Red LED solid in OFFLINE or FIRE state when no active animation
  if (fbType == FB_NONE) {
    if (currentState == STATE_OFFLINE || currentState == STATE_FIRE) {
      digitalWrite(PIN_LED_RED, HIGH);
      digitalWrite(PIN_LED_GRN, LOW);
    }
    return;
  }

  unsigned long elapsed = millis() - fbStartMs;

  if (fbType == FB_AUTH_OK) {
    // Quick 150ms beep, Green LED on for 500ms
    if (elapsed >= 150) digitalWrite(PIN_BUZZER, LOW);
    if (elapsed >= 500) {
      digitalWrite(PIN_LED_GRN, LOW);
      fbType = FB_NONE;
    }
  } else if (fbType == FB_ASSIGN_OK) {
    // 250ms beep, Green LED on for 1500ms
    if (elapsed >= 250) digitalWrite(PIN_BUZZER, LOW);
    if (elapsed >= 1500) {
      digitalWrite(PIN_LED_GRN, LOW);
      fbType = FB_NONE;
    }
  } else if (fbType == FB_DENY) {
    // 3 fast red blinks + 3 short beeps (120ms ON, 120ms OFF)
    int phase = elapsed / 120;
    if (phase >= 6) {
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_BUZZER, LOW);
      fbType = FB_NONE;
    } else {
      bool on = (phase % 2 == 0);
      digitalWrite(PIN_LED_RED, on ? HIGH : LOW);
      digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
    }
  }
}

void enterState(HallState next) {
  if (currentState == next) return;
  currentState = next;
  switch (next) {
    case STATE_OFFLINE:
      centralOnline = false;
      activeCard = "";
      digitalWrite(PIN_LED_GRN, LOW);
      digitalWrite(PIN_LED_RED, HIGH);
      Serial.println("\n[STATUS] >>> ระบบขัดข้อง (OFFLINE - ขาดการติดต่อกับระบบกลาง) <<<");
      break;
    case STATE_FIRE:
      activeCard = "";
      digitalWrite(PIN_LED_GRN, LOW);
      digitalWrite(PIN_LED_RED, HIGH);
      Serial.println("\n[STATUS] >>> งดให้บริการ (FIRE MODE - โหมดเพลิงไหม้) <<<");
      break;
    case STATE_WAIT_CARD:
      activeCard = "";
      digitalWrite(PIN_LED_RED, LOW);
      Serial.println("\n[READY] กรุณาแตะบัตร (กดปุ่ม GPIO 4 หรือพิมพ์ ALL / STAFF / EXPIRED):");
      break;
    case STATE_WAIT_AUTH_RESP:
      Serial.printf("[AUTH] กำลังตรวจสอบสิทธิ์บัตร %s ...\n", activeCard.c_str());
      break;
    case STATE_WAIT_FLOOR:
      floorSelectStartMs = millis();
      lastCountdownPrintMs = floorSelectStartMs;
      Serial.printf("[CARD OK: %s] กรุณาเลือกชั้นปลายทาง (1-%d) ภายใน 10 วินาที:\n", activeCard.c_str(), N_FLOORS);
      break;
    case STATE_WAIT_DISPATCH_RESP:
      Serial.println("[DISPATCH] กำลังส่งคำขอเลือกลิฟต์ไปยังระบบกลาง...");
      break;
  }
}

void sendAuthRequest(const String& card) {
  if (!mqtt.connected() || !centralOnline) {
    triggerFeedback(FB_DENY);
    enterState(STATE_OFFLINE);
    return;
  }

  activeCard = card;
  seqCounter++;
  pendingSeq = seqCounter;

  StaticJsonDocument<256> doc;
  doc["type"] = "AUTH";
  doc["hall"] = HALL_FLOOR;
  doc["card"] = card;
  doc["seq"]  = pendingSeq;

  char payload[256];
  serializeJson(doc, payload);

  reqSentMs = millis();
  if (!mqtt.publish(TOPIC_REQ, payload)) {
    Serial.println("[ERR] ส่งคำขอ AUTH ไม่สำเร็จ (MQTT publish failed)");
    triggerFeedback(FB_DENY);
    enterState(STATE_OFFLINE);
    return;
  }
  Serial.printf("[MQTT TX] %s -> %s\n", TOPIC_REQ, payload);
  enterState(STATE_WAIT_AUTH_RESP);
}

void sendDispatchRequest(int targetFloor) {
  if (!mqtt.connected() || !centralOnline) {
    triggerFeedback(FB_DENY);
    enterState(STATE_OFFLINE);
    return;
  }

  seqCounter++;
  pendingSeq = seqCounter;

  StaticJsonDocument<256> doc;
  doc["type"] = "DISPATCH";
  doc["hall"] = HALL_FLOOR;
  doc["card"] = activeCard;
  doc["to"]   = targetFloor;
  doc["seq"]  = pendingSeq;

  char payload[256];
  serializeJson(doc, payload);

  reqSentMs = millis();
  if (!mqtt.publish(TOPIC_REQ, payload)) {
    Serial.println("[ERR] ส่งคำขอ DISPATCH ไม่สำเร็จ (MQTT publish failed)");
    triggerFeedback(FB_DENY);
    enterState(STATE_OFFLINE);
    return;
  }
  Serial.printf("[MQTT TX] %s -> %s\n", TOPIC_REQ, payload);
  enterState(STATE_WAIT_DISPATCH_RESP);
}

void publishFireEvent(const char* src) {
  mqtt.publish(TOPIC_SYS_MODE, "FIRE", true); // retained
  StaticJsonDocument<192> ev;
  ev["type"] = "FIRE_TRIGGER";
  ev["hall"] = HALL_FLOOR;
  ev["src"]  = src;
  ev["t"]    = millis();
  char buf[192];
  serializeJson(ev, buf);
  mqtt.publish(TOPIC_EVENT, buf);
}

void triggerFireFromBoard(const char* src) {
  Serial.printf("\n[FIRE] สัญญาณเพลิงไหม้จากบอร์ด (%s)! ส่งสัญญาณ FIRE ไปยังระบบกลาง\n", src);
  isFireMode = true;
  if (mqtt.connected()) {
    publishFireEvent(src);
    pendingFirePublish = false;
  } else {
    pendingFirePublish = true;
  }
  triggerFeedback(FB_DENY);
  enterState(STATE_FIRE);
}

// ===================== MQTT CALLBACK =====================

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }
  msg.trim();

  // 1. Central Heartbeat
  if (strcmp(topic, TOPIC_CENTRAL_HB) == 0) {
    lastCentralHbMs = millis();
    if (!centralOnline || currentState == STATE_OFFLINE) {
      centralOnline = true;
      Serial.println("[HB] เชื่อมต่อระบบกลางสำเร็จ (ONLINE)");
      enterState(isFireMode ? STATE_FIRE : STATE_WAIT_CARD);
    }
    return;
  }

  // 2. System Mode (NORMAL / FIRE)
  if (strcmp(topic, TOPIC_SYS_MODE) == 0) {
    Serial.printf("[MODE] ได้รับโหมดระบบ: %s\n", msg.c_str());
    if (msg == "FIRE") {
      isFireMode = true;
      triggerFeedback(FB_DENY);
      enterState(STATE_FIRE);
    } else if (msg == "NORMAL") {
      isFireMode = false;
      if (centralOnline && mqtt.connected()) {
        Serial.println("[MODE] รีเซ็ตจากโหมดเพลิงไหม้ -> กลับสู่การทำงานปกติ");
        enterState(STATE_WAIT_CARD);
      }
    }
    return;
  }

  // 3. Response to AUTH or DISPATCH
  if (strcmp(topic, TOPIC_RESP) == 0) {
    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, msg);
    if (err) {
      Serial.printf("[ERR] JSON parse failed: %s\n", err.c_str());
      return;
    }

    uint32_t respSeq = doc["seq"] | 0;
    if (respSeq != pendingSeq) {
      Serial.printf("[WARN] ข้ามคำตอบ seq=%u (คาดหวัง seq=%u)\n", respSeq, pendingSeq);
      return;
    }

    unsigned long rttMs = millis() - reqSentMs;
    bool ok = doc["ok"] | false;
    const char* respType = doc["type"] | "";

    if (currentState == STATE_WAIT_AUTH_RESP && strcmp(respType, "AUTH") == 0) {
      if (ok) {
        Serial.printf("[AUTH OK] บัตร %s ผ่านการตรวจสิทธิ์ (RTT: %lu ms)\n", activeCard.c_str(), rttMs);
        triggerFeedback(FB_AUTH_OK);
        enterState(STATE_WAIT_FLOOR);
      } else {
        const char* reason = doc["reason"] | "CARD_DENIED";
        Serial.println("--------------------------------------------------");
        Serial.printf("  >>> ปฏิเสธบัตร: %s <<<\n", reason);
        Serial.printf("  เวลาตอบสนอง (RTT): %lu ms\n", rttMs);
        Serial.println("--------------------------------------------------");
        triggerFeedback(FB_DENY);
        enterState(isFireMode ? STATE_FIRE : STATE_WAIT_CARD);
      }
      return;
    }

    if (currentState == STATE_WAIT_DISPATCH_RESP && strcmp(respType, "DISPATCH") == 0) {
      Serial.println("--------------------------------------------------");
      if (ok) {
        const char* car = doc["car"] | "?";
        Serial.printf("  >>> ไปที่ลิฟต์ %s <<<\n", car);
        Serial.printf("  เวลาตอบสนอง (RTT): %lu ms (เกณฑ์ <= 1000 ms)\n", rttMs);
        triggerFeedback(FB_ASSIGN_OK);
      } else {
        const char* reason = doc["reason"] | "DENIED";
        Serial.printf("  >>> ปฏิเสธคำขอ: %s <<<\n", reason);
        Serial.printf("  เวลาตอบสนอง (RTT): %lu ms\n", rttMs);
        triggerFeedback(FB_DENY);
      }
      Serial.println("--------------------------------------------------");
      enterState(isFireMode ? STATE_FIRE : STATE_WAIT_CARD);
    }
  }
}

// ===================== NETWORK MANAGEMENT (NON-BLOCKING) =====================

void maintainConnections() {
  unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (currentState != STATE_OFFLINE && currentState != STATE_FIRE) {
      enterState(STATE_OFFLINE);
    } else if (centralOnline) {
      enterState(STATE_OFFLINE);
    }
    if (now - lastWifiReconnectMs >= 5000) {
      lastWifiReconnectMs = now;
      Serial.printf("[WiFi] กำลังเชื่อมต่อ %s ...\n", WIFI_SSID);
      WiFi.reconnect();
    }
    return;
  }

  if (!mqtt.connected()) {
    // Immediately mark offline (< 3s requirement) before attempting TCP connect
    if (centralOnline || (currentState != STATE_OFFLINE && currentState != STATE_FIRE)) {
      enterState(STATE_OFFLINE);
    }
    if (now - lastMqttReconnectMs >= 2000) {
      lastMqttReconnectMs = now;
      Serial.printf("[MQTT] กำลังเชื่อมต่อ %s:%d ...\n", MQTT_BROKER, MQTT_PORT);
      if (mqtt.connect(MQTT_CLIENT_ID)) {
        Serial.println("[MQTT] เชื่อมต่อ Broker สำเร็จ! รอสัญญาณ Heartbeat จากระบบกลาง...");
        if (pendingFirePublish) {
          publishFireEvent("BOARD_ISR_QUEUED");
          pendingFirePublish = false;
        }
        mqtt.subscribe(TOPIC_RESP, 1);
        mqtt.subscribe(TOPIC_CENTRAL_HB, 0);
        mqtt.subscribe(TOPIC_SYS_MODE, 1);
      } else {
        Serial.printf("[MQTT] เชื่อมต่อไม่สำเร็จ (rc=%d)\n", mqtt.state());
      }
    }
    return;
  }

  // Send Hall Heartbeat every Thb (1s)
  if (now - lastHbSentMs >= T_HB_MS) {
    lastHbSentMs = now;
    StaticJsonDocument<128> hb;
    hb["hall"] = HALL_FLOOR;
    hb["t"]    = now;
    char buf[128];
    serializeJson(hb, buf);
    mqtt.publish(TOPIC_HALL_HB, buf);
  }

  // Check Central Heartbeat timeout (Toff = 3s)
  if (centralOnline && (now - lastCentralHbMs > T_OFF_MS)) {
    enterState(STATE_OFFLINE);
  }
}

// ===================== SERIAL INPUT HANDLER =====================

void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "FIRE") {
    triggerFireFromBoard("SERIAL_CMD");
    return;
  }

  if (currentState == STATE_OFFLINE) {
    Serial.println("[DENIED] ระบบขัดข้อง ไม่สามารถรับคำขอได้ในขณะนี้");
    triggerFeedback(FB_DENY);
    return;
  }

  if (currentState == STATE_FIRE) {
    Serial.println("[DENIED] งดให้บริการ (โหมดเพลิงไหม้) กรุณารีเซ็ตจากแดชบอร์ด");
    triggerFeedback(FB_DENY);
    return;
  }

  if (currentState == STATE_WAIT_CARD) {
    if (cmd == "1" || cmd == "ALL") {
      sendAuthRequest("ALL");
    } else if (cmd == "2" || cmd == "STAFF") {
      sendAuthRequest("STAFF");
    } else if (cmd == "3" || cmd == "EXPIRED") {
      sendAuthRequest("EXPIRED");
    } else {
      Serial.println("[WARN] บัตรไม่รู้จัก กรุณาพิมพ์ ALL, STAFF หรือ EXPIRED (หรือ 1, 2, 3)");
    }
    return;
  }

  if (currentState == STATE_WAIT_FLOOR) {
    int targetFloor = cmd.toInt();
    if (targetFloor < 1 || targetFloor > N_FLOORS) {
      Serial.printf("[WARN] กรุณาระบุชั้น 1 ถึง %d เท่านั้น\n", N_FLOORS);
      return;
    }
    if (targetFloor == HALL_FLOOR) {
      Serial.printf("[WARN] คุณอยู่ที่ชั้น %d อยู่แล้ว กรุณาเลือกชั้นอื่น\n", HALL_FLOOR);
      return;
    }
    sendDispatchRequest(targetFloor);
    return;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        handleSerialCommand(serialLine);
        serialLine = "";
      }
    } else {
      serialLine += c;
    }
  }
}

// ===================== SETUP & LOOP =====================

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED_GRN, LOW);
  digitalWrite(PIN_LED_RED, HIGH); // Start in OFFLINE indication until Central HB arrives
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(PIN_BTN_CARD, INPUT_PULLUP);
  pinMode(PIN_BTN_FIRE, INPUT_PULLUP);
  pinMode(PIN_BTN_BOOT, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_BTN_CARD), isrCardButton, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_FIRE), isrFireButton, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_BOOT), isrFireButton, FALLING);

  printWelcomeBanner();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  lastWifiReconnectMs = millis();

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setBufferSize(1024);
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(mqttCallback);

  lastCentralHbMs = millis();
  Serial.println("[STATUS] >>> ระบบขัดข้อง (OFFLINE - กำลังรอการเชื่อมต่อระบบกลาง) <<<");
}

void loop() {
  unsigned long now = millis();

  // 1. Consume ISR flags safely in main loop
  if (fireBtnFlag) {
    fireBtnFlag = false;
    triggerFireFromBoard("BOARD_ISR");
  }
  if (cardBtnFlag) {
    cardBtnFlag = false;
    if (currentState == STATE_WAIT_CARD) {
      Serial.println("[ISR] ปุ่มแตะบัตร GPIO 4 ถูกกด -> ส่งตรวจสิทธิ์บัตร ALL");
      sendAuthRequest("ALL");
    } else if (currentState == STATE_OFFLINE) {
      Serial.println("[DENIED] ระบบขัดข้อง ไม่สามารถแตะบัตรได้");
      triggerFeedback(FB_DENY);
    } else if (currentState == STATE_FIRE) {
      Serial.println("[DENIED] งดให้บริการ (โหมดเพลิงไหม้)");
      triggerFeedback(FB_DENY);
    }
  }

  // 2. Maintain Wi-Fi & MQTT (non-blocking)
  maintainConnections();
  if (mqtt.connected()) {
    mqtt.loop();
  }

  // 3. Poll Serial Monitor input
  pollSerial();

  // 4. Non-blocking state timers
  now = millis();
  if (currentState == STATE_WAIT_FLOOR) {
    unsigned long elapsed = now - floorSelectStartMs;
    if (elapsed >= FLOOR_TIMEOUT_MS) {
      Serial.println("\n[TIMEOUT] หมดเวลาเลือกชั้น (10 วินาที) -> กลับสู่สถานะรอบัตร");
      triggerFeedback(FB_DENY);
      enterState(isFireMode ? STATE_FIRE : STATE_WAIT_CARD);
    } else if (now - lastCountdownPrintMs >= 3000) {
      lastCountdownPrintMs = now;
      Serial.printf("  ...เหลือเวลาเลือกชั้น %lu วินาที...\n", (FLOOR_TIMEOUT_MS - elapsed) / 1000);
    }
  } else if (currentState == STATE_WAIT_AUTH_RESP || currentState == STATE_WAIT_DISPATCH_RESP) {
    if (now - reqSentMs >= RESP_TIMEOUT_MS) {
      Serial.println("[TIMEOUT] ไม่ได้รับคำตอบจากระบบกลางภายใน 3 วินาที");
      triggerFeedback(FB_DENY);
      // If Central HB is still alive, return to WAIT_CARD; otherwise go OFFLINE
      if (centralOnline && mqtt.connected() && (now - lastCentralHbMs <= T_OFF_MS)) {
        enterState(isFireMode ? STATE_FIRE : STATE_WAIT_CARD);
      } else {
        enterState(STATE_OFFLINE);
      }
    }
  }

  // 5. Update non-blocking LED/Buzzer feedback
  updateFeedback();
}
