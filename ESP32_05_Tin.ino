
/*
  HyPER ESP32 #5 - REVISED SORTING CONTROL

  GPIO18 = Shared entrance servo
  GPIO19 = Tin gate servo
  GPIO35 = Inductive NPN sensor
  GPIO25 = HC-SR04 TRIG
  GPIO32 = HC-SR04 ECHO (3.3V divider)

  STANDBY:
    Entrance UP, Tin DOWN

  DETECTION:
    Selected gate UP FIRST (wait until settled / PET ACK)
    Entrance DOWN only after selected gate is ready
    Hold
    Entrance UP
    Selected gate DOWN
    READY only after all gates are closed and sensors clear

  ESP32 #6 handles the PET gate by ESP-NOW.
  ESP32 #1 handles points.

  Serial Monitor: 115200 baud
  Commands:
    STATUS
    HOME
    ENT DOWN
    ENT UP
    TIN UP
    TIN DOWN

  Remove servo horns for initial calibration.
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

const uint8_t NODE_ID = 5;
const uint8_t MAIN_ID = 1;
const uint8_t PET_ID = 6;
const uint8_t CHANNEL = 1;

const uint32_t MAGIC = 0x48595032;

const int ENTRANCE_PIN = 18;
const int TIN_PIN = 19;
const int METAL_PIN = 35;
const int TRIG_PIN = 25;
const int ECHO_PIN = 32;

const int METAL_ACTIVE = LOW;

// REVERSED ANGLES FROM PREVIOUS CODE
const int ENTRANCE_UP = 90;
const int ENTRANCE_DOWN = 10;

const int TIN_DOWN = 90;
const int TIN_UP = 10;

// Servo timing
const uint32_t STEP_INTERVAL_MS = 20;
const uint32_t SERVO_SETTLE_MS = 250;
const uint32_t CLASSIFY_DELAY_MS = 500;
const uint32_t GATE_HOLD_MS = 1500;
const uint32_t CLEAR_DELAY_MS = 600;
const uint32_t EXIT_TIMEOUT_MS = 5000;
const uint32_t PET_WAIT_MS = 6500;

const float BIN_FULL_CM = 8.0f;

// ---------- ESP-NOW PACKETS ----------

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

static_assert(sizeof(Packet) == 16, "Packet size mismatch");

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

    if (position == target) reachedAt = millis();
  }

  bool settled() const {
    return position == target &&
           reachedAt != 0 &&
           (uint32_t)(millis() - reachedAt) >=
             SERVO_SETTLE_MS;
  }
};

SmoothServo entrance;
SmoothServo tin;

// ---------- STORAGE ----------

Preferences prefs;

struct SavedData {
  uint32_t tinPending = 0;
  uint32_t petPending = 0;
};

SavedData saved;
bool storageOK = false;

bool saveData() {
  if (!storageOK) return false;

  if (prefs.putBytes("events", &saved, sizeof(saved))
      != sizeof(saved)) {
    storageOK = false;
    Serial.println("STORAGE ERROR");
    return false;
  }

  return true;
}

// ---------- SYSTEM STATE ----------

bool mainHeard = false;
bool mainPermitted = false;
uint32_t mainAt = 0;

bool petHeard = false;
bool petDetected = false;
bool petBinOK = false;
bool petCreditOK = false;
uint32_t petAt = 0;

bool rawMetal = false;
bool metalDetected = false;
uint32_t metalAt = 0;

float binCM = -1;
bool binValid = false;

uint32_t rangeAt = 0;
uint32_t statusAt = 0;
uint32_t beatAt = 0;
uint32_t retryAt = 0;
uint32_t commandAt = 0;
uint32_t clearAt = 0;
uint32_t phaseAt = 0;

uint32_t transactionID = 0;
uint8_t selectedRoute = 0;
bool petACK = false;

String inputLine;

enum Phase : uint8_t {
  WAIT_CLEAR,
  ARMED,
  CLASSIFY,
  ENTRANCE_GOING_DOWN,
  SELECTED_GOING_UP,
  HOLDING,
  ENTRANCE_GOING_UP,
  SELECTED_GOING_DOWN,
  VERIFY_CLEAR,
  ABORTING
};

Phase phase = WAIT_CLEAR;

bool elapsed(uint32_t start, uint32_t duration) {
  return (uint32_t)(millis() - start) >= duration;
}

bool mainOnline() {
  return mainHeard && mainPermitted &&
         !elapsed(mainAt, 1800);
}

bool petOnline() {
  return petHeard && !elapsed(petAt, 1600);
}

bool tinBinOK() {
  return binValid && binCM > BIN_FULL_CM &&
         binCM <= 400;
}

bool systemOnline() {
  return radioOK && storageOK && mainOnline();
}

bool allClear() {
  return !metalDetected && !petDetected;
}

// ---------- RADIO ----------

void queuePacket(const uint8_t *data, int len) {
  if (!inbox || len != sizeof(Packet)) return;

  Packet p;
  memcpy(&p, data, sizeof(p));

  if (p.magic != MAGIC || p.version != 1) return;
  if (p.src != MAIN_ID && p.src != PET_ID) return;
  if (p.dst != NODE_ID && p.dst != 0) return;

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

  Serial.print("NODE5 MAC: ");
  Serial.println(WiFi.macAddress());

  return true;
}

// ---------- SENSORS ----------

void updateMetal() {
  bool raw = digitalRead(METAL_PIN) == METAL_ACTIVE;

  if (raw != rawMetal) {
    rawMetal = raw;
    metalAt = millis();
  }

  if (raw != metalDetected &&
      elapsed(metalAt, 150)) {
    metalDetected = raw;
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

// ---------- MECHANISM ----------

void homeServos() {
  entrance.move(ENTRANCE_UP);
  tin.move(TIN_DOWN);
}

void commandPET(bool open) {
  sendPacket(
    PET_ID,
    PET_GATE_COMMAND,
    transactionID,
    open ? 1 : 0
  );
  commandAt = millis();
}

void abortTransaction() {
  Serial.println("SORT CANCELLED - RETURNING HOME");

  // No point awarded.
  entrance.move(ENTRANCE_UP);
  phase = ABORTING;
  phaseAt = millis();
}

void beginRoute(uint8_t route) {
  selectedRoute = route;

  transactionID = esp_random();
  if (!transactionID) transactionID = 1;

  petACK = false;

  // FIRST: open the correct sorting gate while entrance remains UP.
  // Only lower entrance after servo settles / PET node acknowledges opening.
  phase = SELECTED_GOING_UP;
  phaseAt = millis();

  if (route == 5) {
    tin.move(TIN_UP);
    Serial.println("TIN GATE UP FIRST; ENTRANCE HELD UP");
  } else {
    commandPET(true);
    Serial.println("PET GATE UP FIRST; ENTRANCE HELD UP");
  }
}

void finishRoute() {
  uint32_t id = transactionID;
  uint8_t route = selectedRoute;

  homeServos();

  // Sensor clearance is a proxy, not physical
  // proof that the item reached the bin.
  if (route == 5) {
    saved.tinPending = id;

    if (saveData()) {
      sendPacket(MAIN_ID, DEPOSIT, id);
      Serial.println("TIN DEPOSIT SENT");
    }

  } else if (route == 6) {
    saved.petPending = id;

    if (saveData()) {
      sendPacket(PET_ID, PET_CREDIT_GRANT, id, 1);
      Serial.println("PET DEPOSIT GRANTED");
    }
  }

  selectedRoute = 0;
  transactionID = 0;
  clearAt = 0;
  phase = WAIT_CLEAR;
}

void processPackets() {
  Packet p;

  while (inbox &&
         xQueueReceive(inbox, &p, 0) == pdTRUE) {

    if (p.src == MAIN_ID) {
      if (p.kind == HEARTBEAT) {
        mainHeard = true;
        mainPermitted = p.value == 1;
        mainAt = millis();
      }

      if (p.kind == DEPOSIT_ACK &&
          saved.tinPending &&
          p.id == saved.tinPending) {
        saved.tinPending = 0;
        saveData();
      }

      continue;
    }

    if (p.kind == PET_TELEMETRY) {
      petHeard = true;
      petAt = millis();

      petDetected = (p.value & 1) != 0;
      petBinOK = (p.value & 2) != 0;
      petCreditOK = (p.value & 4) != 0;
    }

    if (p.kind == PET_GATE_ACK &&
        p.id == transactionID &&
        selectedRoute == PET_ID) {

      if (phase == SELECTED_GOING_UP &&
          p.value == 1) {
        petACK = true;
      }

      if (phase == SELECTED_GOING_DOWN &&
          p.value == 0) {
        petACK = true;
      }
    }

    if (p.kind == PET_CREDIT_ACK &&
        saved.petPending &&
        p.id == saved.petPending) {
      saved.petPending = 0;
      saveData();
    }
  }
}

void updateSorting() {
  uint32_t now = millis();

  // Brief radio interruption does NOT latch
  // permanent SORTING FAULT.
  if (!systemOnline()) {
    if (phase != WAIT_CLEAR &&
        phase != ARMED &&
        phase != CLASSIFY &&
        phase != ABORTING) {
      abortTransaction();
    }
    return;
  }

  switch (phase) {

    case WAIT_CLEAR:
      if (allClear() &&
          !saved.tinPending &&
          !saved.petPending) {

        if (!clearAt) clearAt = now;

        if (elapsed(clearAt, CLEAR_DELAY_MS)) {
          clearAt = 0;
          phase = ARMED;
        }
      } else {
        clearAt = 0;
      }
      break;

    case ARMED:
      if (metalDetected ||
          (petOnline() && petDetected)) {
        phase = CLASSIFY;
        phaseAt = now;
      }
      break;

    case CLASSIFY:
      if (allClear()) {
        phase = WAIT_CLEAR;
        clearAt = 0;
        break;
      }

      if (elapsed(phaseAt, CLASSIFY_DELAY_MS)) {
        if (metalDetected && tinBinOK()) {
          beginRoute(5);

        } else if (!metalDetected &&
                   petOnline() &&
                   petDetected &&
                   petBinOK &&
                   petCreditOK) {
          beginRoute(6);

        } else {
          phase = WAIT_CLEAR;
          clearAt = 0;
        }
      }
      break;

    case SELECTED_GOING_UP:
      if (selectedRoute == 5) {
        if (tin.settled()) {
          entrance.move(ENTRANCE_DOWN);
          phase = ENTRANCE_GOING_DOWN;
          phaseAt = now;
          Serial.println("TIN UP/SETTLED -> ENTRANCE GOING DOWN");
        }
      } else {
        if (petACK) {
          // #6 ACK means PET command reached its target and settled.
          petACK = false;
          entrance.move(ENTRANCE_DOWN);
          phase = ENTRANCE_GOING_DOWN;
          phaseAt = now;
          Serial.println("PET UP/ACK -> ENTRANCE GOING DOWN");

        } else if (elapsed(phaseAt, PET_WAIT_MS)) {
          abortTransaction();

        } else if (elapsed(commandAt, 400)) {
          commandPET(true);
        }
      }
      break;

    case ENTRANCE_GOING_DOWN:
      if (entrance.settled()) {
        phase = HOLDING;
        phaseAt = now;
        Serial.println("ENTRANCE DOWN; SORTING DROP HOLD");
      }
      break;

    case HOLDING:
      if (elapsed(phaseAt, GATE_HOLD_MS)) {
        entrance.move(ENTRANCE_UP);
        phase = ENTRANCE_GOING_UP;
        phaseAt = now;

        Serial.println("ENTRANCE GOING UP");
      }
      break;

    case ENTRANCE_GOING_UP:
      if (entrance.settled()) {
        phase = SELECTED_GOING_DOWN;
        phaseAt = now;
        petACK = false;

        if (selectedRoute == 5) {
          tin.move(TIN_DOWN);
          Serial.println("TIN GATE GOING DOWN");
        } else {
          commandPET(false);
          Serial.println("PET GATE GOING DOWN");
        }
      }
      break;

    case SELECTED_GOING_DOWN:
      if (selectedRoute == 5) {
        if (tin.settled()) {
          phase = VERIFY_CLEAR;
          phaseAt = now;
        }
      } else {
        if (petACK) {
          phase = VERIFY_CLEAR;
          phaseAt = now;
          petACK = false;

        } else if (elapsed(phaseAt, PET_WAIT_MS)) {
          abortTransaction();

        } else if (elapsed(commandAt, 400)) {
          commandPET(false);
        }
      }
      break;

    case VERIFY_CLEAR:
      if ((selectedRoute == 5 && !metalDetected) ||
          (selectedRoute == 6 &&
           petOnline() && !petDetected)) {

        finishRoute();

      } else if (elapsed(phaseAt, EXIT_TIMEOUT_MS)) {
        Serial.println("ITEM NOT CLEARED - NO CREDIT");
        abortTransaction();
      }
      break;

    case ABORTING:
      if (entrance.settled()) {
        tin.move(TIN_DOWN);

        if (selectedRoute == PET_ID)
          commandPET(false);

        if (tin.settled() &&
            elapsed(phaseAt, 800)) {
          selectedRoute = 0;
          transactionID = 0;
          clearAt = 0;
          phase = WAIT_CLEAR;
        }
      }
      break;
  }
}

// ---------- STATUS / SERIAL ----------

void sendStatus() {
  int16_t state = NODE_OFF;

  if (!storageOK || !binValid)
    state = NODE_FAULT;
  else if (!tinBinOK())
    state = NODE_FULL;
  else if (!systemOnline())
    state = NODE_OFF;
  else if (phase == ARMED)
    state = NODE_READY;
  else
    state = NODE_BUSY;

  sendPacket(
    MAIN_ID, HYPER_STATUS,
    0, state,
    binValid ? int16_t(binCM * 10) : -1
  );
}

void handleSerial(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "STATUS") {
    Serial.printf(
      "METAL=%d PET=%d MAIN=%d PETLINK=%d "
      "BIN=%.1fcm PHASE=%d "
      "ENT=%d/%d TIN=%d/%d "
      "TINPENDING=%lu PETPENDING=%lu\n",
      metalDetected, petDetected,
      mainOnline(), petOnline(),
      binCM, phase,
      entrance.position, entrance.target,
      tin.position, tin.target,
      (unsigned long)saved.tinPending,
      (unsigned long)saved.petPending
    );
  }

  // Bench calibration only.
  // No points are awarded by these commands.
  if (phase == WAIT_CLEAR || phase == ARMED) {
    if (command == "HOME") {
      homeServos();
    } else if (command == "ENT DOWN") {
      entrance.move(ENTRANCE_DOWN);
    } else if (command == "ENT UP") {
      entrance.move(ENTRANCE_UP);
    } else if (command == "TIN UP") {
      tin.move(TIN_UP);
    } else if (command == "TIN DOWN") {
      tin.move(TIN_DOWN);
    }
  }
}

// ---------- SETUP ----------

void setup() {
  Serial.begin(115200);

  pinMode(METAL_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  rawMetal = metalDetected =
    digitalRead(METAL_PIN) == METAL_ACTIVE;

  entrance.begin(ENTRANCE_PIN, ENTRANCE_UP);
  tin.begin(TIN_PIN, TIN_DOWN);

  storageOK = prefs.begin("hypersort5", false);

  if (storageOK) {
    size_t len = prefs.getBytesLength("events");

    if (len == sizeof(saved)) {
      storageOK =
        prefs.getBytes("events", &saved, sizeof(saved))
        == sizeof(saved);
    } else if (len != 0) {
      storageOK = false;
    }
  }

  if (!startRadio())
    Serial.println("ESP-NOW START FAILED");

  Serial.println("HyPER NODE #5 READY");
  Serial.println("Entrance UP, Tin DOWN");
  Serial.println("Speed: 20 ms/degree");
}

// ---------- LOOP ----------

void loop() {
  updateMetal();

  entrance.update();
  tin.update();

  processPackets();

  if (elapsed(rangeAt, 700)) {
    rangeAt = millis();
    measureBin();
  }

  // Keep PET controller informed independently
  // of whether PET telemetry is received.
  if (elapsed(beatAt, 200)) {
    beatAt = millis();

    sendPacket(
      PET_ID, COORD_BEAT, 0,
      systemOnline() ? 1 : 0
    );
  }

  updateSorting();

  if (elapsed(retryAt, 650)) {
    retryAt = millis();

    if (saved.tinPending)
      sendPacket(MAIN_ID, DEPOSIT,
                 saved.tinPending);

    if (saved.petPending)
      sendPacket(PET_ID, PET_CREDIT_GRANT,
                 saved.petPending, 1);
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
