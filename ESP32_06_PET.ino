
/*
  HyPER ESP32 #6 - REVISED PET GATE

  GPIO23 = PET gate servo
  GPIO34 = Capacitive PNP sensor
  GPIO26 = HC-SR04 TRIG
  GPIO33 = HC-SR04 ECHO (3.3V divider)

  NORMAL: PET gate DOWN (90 degrees)
  OPEN:   PET gate UP (10 degrees)

  Receives OPEN/CLOSE commands from #5.
  Replies with ACK after smooth movement.

  Serial commands:
    STATUS
    PET UP
    PET DOWN
    HOME
*/

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <esp_system.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ---------- CONFIG ----------

const uint8_t NODE_ID = 6;
const uint8_t MAIN_ID = 1;
const uint8_t COORD_ID = 5;
const uint8_t CHANNEL = 1;

const uint32_t MAGIC = 0x48595032;

const int SERVO_PIN = 23;
const int SENSOR_PIN = 34;
const int TRIG_PIN = 26;
const int ECHO_PIN = 33;

const int SENSOR_ACTIVE = HIGH;

// REVERSED FROM PREVIOUS CODE
const int PET_DOWN = 90;
const int PET_UP = 10;

const uint32_t STEP_INTERVAL_MS = 20;
const uint32_t SERVO_SETTLE_MS = 250;
const float BIN_FULL_CM = 8.0f;

// ---------- PROTOCOL ----------

enum PacketKind : uint8_t {
  HEARTBEAT = 1,
  HYPER_STATUS = 2,
  DISPENSE = 3,
  RESULT = 4,
  DEPOSIT = 5,
  DEPOSIT_ACK = 6,
  SERVICE_CLEAR = 7,
  PET_TELEMETRY = 8,
  PET_GATE_COMMAND = 9,
  PET_GATE_ACK = 10,
  PET_CREDIT_GRANT = 11,
  COORD_BEAT = 12,
  PET_CREDIT_ACK = 13
};

enum NodeState : int16_t {
  NODE_READY = 0,
  NODE_BUSY = 1,
  NODE_FULL = 2,
  NODE_FAULT = 3,
  NODE_OFF = 4
};

struct __attribute__((packed)) Packet {
  uint32_t magic;
  uint8_t src;
  uint8_t dst;
  uint8_t kind;
  uint8_t version;
  uint32_t id;
  int16_t value;
  int16_t extra;
};

static_assert(sizeof(Packet) == 16, "Packet mismatch");

const uint8_t BROADCAST_MAC[6] = {
  255, 255, 255, 255, 255, 255
};

QueueHandle_t inbox = nullptr;
bool radioOK = false;

// ---------- SMOOTH SERVO ----------

struct SmoothServo {
  Servo servo;
  int position = 90;
  int target = 90;

  uint32_t lastStep = 0;
  uint32_t reachedAt = 0;

  void begin(int pin, int initial) {
    servo.setPeriodHertz(50);
    servo.attach(pin, 500, 2400);

    position = constrain(initial, 0, 180);
    target = position;
    servo.write(position);

    lastStep = millis();
    reachedAt = millis();
  }

  void move(int angle) {
    target = constrain(angle, 0, 180);
    if (position != target) reachedAt = 0;
  }

  void update() {
    if (position == target) {
      if (!reachedAt) reachedAt = millis();
      return;
    }

    if ((uint32_t)(millis() - lastStep) <
        STEP_INTERVAL_MS) return;

    lastStep = millis();
    position += position < target ? 1 : -1;
    servo.write(position);

    if (position == target)
      reachedAt = millis();
  }

  bool settled() const {
    return position == target &&
           reachedAt != 0 &&
           (uint32_t)(millis() - reachedAt) >=
             SERVO_SETTLE_MS;
  }
};

SmoothServo petGate;

// ---------- STORAGE ----------

Preferences prefs;

struct SavedCredit {
  uint32_t lastID = 0;
  uint32_t pendingID = 0;
};

SavedCredit saved;
bool storageOK = false;

bool rawPET = false;
bool petDetected = false;
uint32_t detectAt = 0;

bool mainHeard = false;
bool mainAllowed = false;
uint32_t mainAt = 0;

bool coordHeard = false;
bool coordAllowed = false;
uint32_t coordAt = 0;

bool binValid = false;
float binCM = -1;

uint32_t rangeAt = 0;
uint32_t statusAt = 0;
uint32_t telemetryAt = 0;
uint32_t creditRetryAt = 0;
uint32_t ackAt = 0;

uint32_t commandID = 0;
bool commandOpen = false;
bool commandActive = false;

String inputLine;

// ---------- HELPERS ----------

bool elapsed(uint32_t start, uint32_t duration) {
  return (uint32_t)(millis() - start) >= duration;
}

bool mainOnline() {
  return mainHeard && mainAllowed &&
         !elapsed(mainAt, 1800);
}

bool coordinatorOnline() {
  return coordHeard && coordAllowed &&
         !elapsed(coordAt, 1300);
}

bool binReady() {
  return binValid && binCM > BIN_FULL_CM &&
         binCM <= 400;
}

bool controllerReady() {
  return radioOK && storageOK &&
         mainOnline() && coordinatorOnline();
}

bool saveData() {
  if (!storageOK) return false;

  if (prefs.putBytes(
        "credit", &saved, sizeof(saved)
      ) != sizeof(saved)) {
    storageOK = false;
    Serial.println("STORAGE ERROR");
    return false;
  }

  return true;
}

// ---------- ESP-NOW ----------

void queuePacket(const uint8_t *data, int len) {
  if (!inbox || len != sizeof(Packet)) return;

  Packet p;
  memcpy(&p, data, sizeof(p));

  if (p.magic != MAGIC || p.version != 1) return;
  if (p.src != MAIN_ID && p.src != COORD_ID)
    return;
  if (p.dst != NODE_ID && p.dst != 0)
    return;

  xQueueSend(inbox, &p, 0);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t *,
               const uint8_t *data, int len) {
  queuePacket(data, len);
}
#else
void onReceive(const uint8_t *,
               const uint8_t *data, int len) {
  queuePacket(data, len);
}
#endif

bool sendPacket(uint8_t dst, uint8_t kind,
                uint32_t id = 0,
                int16_t value = 0,
                int16_t extra = 0) {
  if (!radioOK) return false;

  Packet p = {
    MAGIC, NODE_ID, dst, kind, 1,
    id, value, extra
  };

  return esp_now_send(
    BROADCAST_MAC,
    reinterpret_cast<const uint8_t *>(&p),
    sizeof(p)
  ) == ESP_OK;
}

bool startRadio() {
  inbox = xQueueCreate(32, sizeof(Packet));
  if (!inbox) return false;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

  if (esp_wifi_set_channel(
        CHANNEL, WIFI_SECOND_CHAN_NONE
      ) != ESP_OK) return false;

  if (esp_now_init() != ESP_OK) return false;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK)
    return false;

  if (esp_now_register_recv_cb(onReceive) != ESP_OK)
    return false;

  radioOK = true;

  Serial.print("NODE6 MAC: ");
  Serial.println(WiFi.macAddress());

  return true;
}

// ---------- SENSOR ----------

void updatePETSensor() {
  bool raw = digitalRead(SENSOR_PIN) == SENSOR_ACTIVE;

  if (raw != rawPET) {
    rawPET = raw;
    detectAt = millis();
  }

  if (raw != petDetected &&
      elapsed(detectAt, 150)) {
    petDetected = raw;
  }
}

void measureBin() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long pulse = pulseIn(ECHO_PIN, HIGH, 26000);

  if (!pulse) {
    binValid = false;
    binCM = -1;
    return;
  }

  binCM = pulse * 0.0343f / 2.0f;
  binValid = binCM >= 2 && binCM <= 400;
}

// ---------- PET SERVO ----------

void sendGateACK() {
  sendPacket(
    COORD_ID,
    PET_GATE_ACK,
    commandID,
    commandOpen ? 1 : 0
  );
}

void commandGate(uint32_t id, bool open) {
  // Reject opening when the system is not ready.
  if (open &&
      (!controllerReady() ||
       !binReady() ||
       saved.pendingID != 0 ||
       id == 0)) {
    Serial.println("PET OPEN BLOCKED");
    return;
  }

  bool duplicate =
    commandActive &&
    commandID == id &&
    commandOpen == open;

  if (!duplicate) {
    commandID = id;
    commandOpen = open;
    commandActive = true;

    petGate.move(open ? PET_UP : PET_DOWN);

    Serial.println(
      open ?
      "PET GATE GOING UP" :
      "PET GATE GOING DOWN"
    );
  }

  if (petGate.settled()) {
    sendGateACK();
    ackAt = millis();
  }
}

void processPackets() {
  Packet p;

  while (inbox &&
         xQueueReceive(inbox, &p, 0) == pdTRUE) {

    if (p.src == MAIN_ID) {
      if (p.kind == HEARTBEAT) {
        mainHeard = true;
        mainAllowed = p.value == 1;
        mainAt = millis();
      }

      if (p.kind == DEPOSIT_ACK &&
          saved.pendingID &&
          p.id == saved.pendingID) {

        saved.pendingID = 0;
        saveData();
      }

      continue;
    }

    if (p.kind == COORD_BEAT) {
      coordHeard = true;
      coordAllowed = p.value == 1;
      coordAt = millis();
    }

    if (p.kind == PET_GATE_COMMAND) {
      commandGate(p.id, p.value == 1);
    }

    if (p.kind == PET_CREDIT_GRANT) {
      if (!p.id || !storageOK) continue;

      if (p.id == saved.lastID) {
        sendPacket(
          COORD_ID, PET_CREDIT_ACK, p.id, 1
        );
        continue;
      }

      if (saved.pendingID) continue;

      SavedCredit old = saved;

      saved.lastID = p.id;
      saved.pendingID = p.id;

      if (!saveData()) {
        saved = old;
        continue;
      }

      sendPacket(
        COORD_ID, PET_CREDIT_ACK, p.id, 1
      );

      sendPacket(MAIN_ID, DEPOSIT, p.id);
      creditRetryAt = millis();

      Serial.println("PET DEPOSIT SENT");
    }
  }
}

void updateGate() {
  // Graceful standby on communication loss.
  if (!controllerReady() || !binReady()) {
    petGate.move(PET_DOWN);
    commandActive = false;
    return;
  }

  // ACK only after movement and settling.
  if (commandActive &&
      petGate.settled() &&
      elapsed(ackAt, 350)) {

    ackAt = millis();
    sendGateACK();
  }
}

// ---------- TELEMETRY ----------

void sendTelemetry() {
  int16_t flags = 0;

  if (petDetected) flags |= 1;
  if (binReady()) flags |= 2;
  if (storageOK && saved.pendingID == 0)
    flags |= 4;

  sendPacket(
    COORD_ID,
    PET_TELEMETRY,
    0, flags,
    petGate.settled() ? 1 : 0
  );
}

void sendStatus() {
  int16_t state = NODE_OFF;

  if (!storageOK || !binValid)
    state = NODE_FAULT;
  else if (!binReady())
    state = NODE_FULL;
  else if (!controllerReady())
    state = NODE_OFF;
  else if (saved.pendingID ||
           petGate.position != PET_DOWN ||
           !petGate.settled())
    state = NODE_BUSY;
  else
    state = NODE_READY;

  sendPacket(
    MAIN_ID, HYPER_STATUS,
    0, state,
    binValid ? int16_t(binCM * 10) : -1
  );
}

// ---------- SERIAL ----------

void handleSerial(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "STATUS") {
    Serial.printf(
      "PET=%d BIN=%.1fcm "
      "MAIN=%d COORD=%d "
      "SERVO=%d TARGET=%d "
      "PENDING=%lu\n",
      petDetected,
      binCM,
      mainOnline(),
      coordinatorOnline(),
      petGate.position,
      petGate.target,
      (unsigned long)saved.pendingID
    );
  }

  // Manual calibration.
  if (command == "PET UP") {
    commandActive = false;
    petGate.move(PET_UP);
  }

  if (command == "PET DOWN" ||
      command == "HOME") {
    commandActive = false;
    petGate.move(PET_DOWN);
  }
}

// ---------- SETUP ----------

void setup() {
  Serial.begin(115200);

  pinMode(SENSOR_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  rawPET = petDetected =
    digitalRead(SENSOR_PIN) == SENSOR_ACTIVE;

  petGate.begin(SERVO_PIN, PET_DOWN);

  storageOK = prefs.begin("hypersort6", false);

  if (storageOK) {
    size_t len = prefs.getBytesLength("credit");

    if (len == sizeof(saved)) {
      storageOK =
        prefs.getBytes(
          "credit", &saved, sizeof(saved)
        ) == sizeof(saved);
    } else if (len != 0) {
      storageOK = false;
    }
  }

  if (!startRadio())
    Serial.println("ESP-NOW START FAILED");

  Serial.println("HyPER NODE #6 READY");
  Serial.println("PET gate DOWN by default");
  Serial.println("Speed: 20 ms/degree");
}

// ---------- LOOP ----------

void loop() {
  updatePETSensor();
  petGate.update();

  processPackets();

  if (elapsed(rangeAt, 700)) {
    rangeAt = millis();
    measureBin();
  }

  updateGate();

  if (elapsed(telemetryAt, 150)) {
    telemetryAt = millis();
    sendTelemetry();
  }

  if (saved.pendingID &&
      elapsed(creditRetryAt, 650)) {
    creditRetryAt = millis();
    sendPacket(
      MAIN_ID, DEPOSIT, saved.pendingID
    );
  }

  if (elapsed(statusAt, 900)) {
    statusAt = millis();
    sendStatus();
  }

  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      handleSerial(inputLine);
      inputLine = "";
    } else if (c != '\r' &&
               inputLine.length() < 80) {
      inputLine += c;
    }
  }

  delay(2);
}
