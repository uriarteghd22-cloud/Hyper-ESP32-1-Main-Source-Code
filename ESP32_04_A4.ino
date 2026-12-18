
/*
  HyPER PAPER DISPENSER
  One 12V DC geared motor (relay ON/OFF) + one IR outlet sensor

  NODE_ID:
  2 = Short Paper
  3 = Long Paper
  4 = A4 Paper

  WIRING:
  GPIO16 -> Relay IN1 (node 2), IN2 (node 3), IN3 (node 4)
  GPIO23 <- IR OUT (3.3V logic only)
  Relay VCC/GND -> 5V PSU/common ground
  12V PSU (+) -> protected relay COM -> NO -> 12V motor (+)
  12V PSU (-) -> motor (-); relay NC remains unused

  IR detects paper -> Main LCD: PULL PAPER GENTLY
  Motor continues while paper is sensed
  IR CLEAR continuously 1500 ms -> stop motor -> RESULT OK
  Main deducts point after RESULT OK
  A motor-run timeout stops jams/uncollected paper.
  WARNING: IR only confirms outlet clearance, NOT single-sheet delivery.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <esp_system.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ================= CONFIGURATION =================

const uint8_t NODE_ID =4 ;  // CHANGE TO 3 OR 4
const uint8_t MASTER_ID = 1;

const uint8_t CHANNEL = 1;
const uint32_t GROUP_MAGIC = 0x48595032;

const int RELAY_PIN = 16;              // Each node uses its own GPIO16.
const bool RELAY_ACTIVE_LOW = true;  // Set false ONLY if your relay is active-HIGH.
const int IR_PIN = 23;
const int IR_ACTIVE_LEVEL = LOW;     // Verify physically for your IR sensor.

// Outlet CLEAR must be continuously stable this long before successful stop.
const uint32_t IR_CLEAR_CONFIRM_MS = 1500;
const uint32_t PAPER_DETECT_TIMEOUT_MS = 90000;
// Hard safety limit: motor stops even if paper is never removed.
const uint32_t MAX_MOTOR_RUN_MS = 120000;
const uint32_t IR_DEBOUNCE_MS = 40;

// ================= ESP-NOW PROTOCOL =================

enum {
  HEARTBEAT = 1,
  HYPER_STATUS = 2,
  DISPENSE = 3,
  RESULT = 4,
  DEPOSIT = 5,
  DEPOSIT_ACK = 6,
  SERVICE_CLEAR = 7
};

enum {
  READY = 0,
  HYPER_BUSY = 1,
  FULL = 2,
  FAULT = 3,
  OFF = 4
};

enum {
  HYPER_OK = 1,
  NO_FEED = 2,
  UNCERTAIN = 3,
  REFUSED = 4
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

static_assert(sizeof(Packet) == 16, "Packet must be 16 bytes");

const uint8_t BROADCAST_MAC[6] = {
  255, 255, 255, 255, 255, 255
};

QueueHandle_t inbox = nullptr;
bool radioReady = false;

// ================= RELAY MOTOR =================
// The relay controls ONLY ON/OFF, not speed or direction.
void setMotor(bool on) {
  digitalWrite(RELAY_PIN, (on == RELAY_ACTIVE_LOW) ? LOW : HIGH);
}

// ================= TRANSACTION STORAGE =================

Preferences prefs;

struct Journal {
  uint32_t id = 0;
  int16_t result = REFUSED;
};

Journal journal;

bool storageOK = false;
bool resultAcknowledged = false;

// ================= MOTOR STATES =================

enum FeedPhase : uint8_t {
  IDLE = 0,
  WAIT_PAPER = 1,
  WAIT_PULL = 2,
  CONFIRM_CLEAR = 3
};

FeedPhase phase = IDLE;

uint32_t phaseStarted = 0;
uint32_t motorStarted = 0;
uint32_t statusAt = 0;
uint32_t lastHeartbeat = 0;

bool masterHeard = false;
bool masterAllowed = false;

// ================= IR SENSOR STATES =================

bool irRaw = false;
bool paperDetected = false;
uint32_t irChangedAt = 0;

// ================= HELPERS =================

bool elapsed(uint32_t start, uint32_t interval) {
  return (uint32_t)(millis() - start) >= interval;
}

bool masterOnline() {
  return radioReady &&
         masterHeard &&
         !elapsed(lastHeartbeat, 1800);
}

bool systemAllowed() {
  return masterOnline() && masterAllowed;
}

void stopMotor() {
  setMotor(false);
}

bool saveJournal() {
  if (!storageOK) return false;

  if (prefs.putBytes(
        "last",
        &journal,
        sizeof(journal)
      ) != sizeof(journal)) {
    storageOK = false;
    return false;
  }

  return true;
}

// ================= ESP-NOW =================

void queuePacket(const uint8_t *data, int length) {
  if (length != sizeof(Packet) || inbox == nullptr) return;

  Packet p;
  memcpy(&p, data, sizeof(p));

  if (p.magic != GROUP_MAGIC) return;
  if (p.version != 1) return;
  if (p.src != MASTER_ID) return;
  if (p.dst != NODE_ID && p.dst != 0) return;

  xQueueSend(inbox, &p, 0);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void receiveCallback(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int length
) {
  queuePacket(data, length);
}
#else
void receiveCallback(
  const uint8_t *mac,
  const uint8_t *data,
  int length
) {
  queuePacket(data, length);
}
#endif

bool sendPacket(
  uint8_t dst,
  uint8_t kind,
  uint32_t id,
  int16_t value,
  int16_t extra
) {
  if (!radioReady) return false;

  Packet p = {
    GROUP_MAGIC,
    NODE_ID,
    dst,
    kind,
    1,
    id,
    value,
    extra
  };

  return esp_now_send(
    BROADCAST_MAC,
    (const uint8_t *)&p,
    sizeof(p)
  ) == ESP_OK;
}

bool initializeRadio() {
  inbox = xQueueCreate(32, sizeof(Packet));
  if (inbox == nullptr) return false;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

  if (esp_wifi_set_channel(
        CHANNEL,
        WIFI_SECOND_CHAN_NONE
      ) != ESP_OK) return false;

  if (esp_now_init() != ESP_OK) return false;

  esp_now_peer_info_t peer = {};

  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) return false;

  if (esp_now_register_recv_cb(
        receiveCallback
      ) != ESP_OK) return false;

  radioReady = true;

  Serial.print("PAPER NODE MAC: ");
  Serial.println(WiFi.macAddress());

  return true;
}

// ================= IR DETECTION =================

void updateIR() {
  bool raw = digitalRead(IR_PIN) == IR_ACTIVE_LEVEL;

  if (raw != irRaw) {
    irRaw = raw;
    irChangedAt = millis();
  }

  if (raw != paperDetected &&
      elapsed(irChangedAt, IR_DEBOUNCE_MS)) {
    paperDetected = raw;
  }
}

// ================= DISPENSING =================

void sendResult(uint32_t id, int16_t result) {
  sendPacket(
    MASTER_ID,
    RESULT,
    id,
    result,
    0
  );
}

void completeTransaction(int16_t result) {
  stopMotor();
  phase = IDLE;

  if (journal.id == 0) return;

  journal.result = result;

  if (!saveJournal()) {
    journal.result = UNCERTAIN;
  }

  resultAcknowledged = false;

  sendResult(journal.id, journal.result);

  Serial.printf(
    "PAPER RESULT id=%lu result=%d\n",
    (unsigned long)journal.id,
    journal.result
  );
}

void beginDispense(uint32_t id) {
  if (id == 0) return;

  // Duplicate transaction: never dispense twice.
  if (journal.id == id) {
    if (phase == IDLE) {
      sendResult(journal.id, journal.result);
    }
    return;
  }

  // Reject requests while processing another sheet.
  if (phase != IDLE) {
    sendResult(id, REFUSED);
    return;
  }

  if (!systemAllowed() || !storageOK) {
    sendResult(id, REFUSED);
    return;
  }

  // Outlet must be clear before starting.
  if (paperDetected) {
    sendResult(id, REFUSED);
    Serial.println("OUTLET BLOCKED");
    return;
  }

  journal.id = id;
  journal.result = UNCERTAIN;

  // Save ID BEFORE motor movement.
  // Prevents duplicate feed after reset/retry.
  if (!saveJournal()) {
    sendResult(id, REFUSED);
    return;
  }

  resultAcknowledged = false;

  phase = WAIT_PAPER;
  phaseStarted = millis();
  motorStarted = millis();

  setMotor(true);
  Serial.println("RELAY ON: START PAPER FEED");
}

void processPackets() {
  if (inbox == nullptr) return;

  Packet p;

  while (xQueueReceive(inbox, &p, 0) == pdTRUE) {

    if (p.kind == HEARTBEAT) {
      masterHeard = true;
      lastHeartbeat = millis();
      masterAllowed = (p.value == 1);

      if (!masterAllowed && phase != IDLE) {
        completeTransaction(UNCERTAIN);
      }

      continue;
    }

    if (p.kind == DISPENSE) {
      beginDispense(p.id);
      continue;
    }

    if (p.kind == SERVICE_CLEAR) {
      if (phase == IDLE &&
          p.id == journal.id) {
        resultAcknowledged = true;
      }
    }
  }
}

void updateFeed() {
  if (phase == IDLE) return;

  // Stop immediately if Main heartbeat is lost or emergency stop is activated.
  if (!systemAllowed()) {
    completeTransaction(UNCERTAIN);
    return;
  }

  // Independent fail-safe if an outlet stays blocked / motor stalls.
  if (elapsed(motorStarted, MAX_MOTOR_RUN_MS)) {
    completeTransaction(UNCERTAIN);
    Serial.println("MOTOR SAFETY TIMEOUT - CHECK PAPER");
    return;
  }

  // Step 1: Feed until the IR detects leading paper.
  if (phase == WAIT_PAPER) {
    if (paperDetected) {
      phase = WAIT_PULL;
      phaseStarted = millis();
      Serial.println("PAPER AT OUTLET - PULL PAPER GENTLY");
    } else if (elapsed(phaseStarted, PAPER_DETECT_TIMEOUT_MS)) {
      completeTransaction(NO_FEED);
      Serial.println("NO PAPER DETECTED - RELAY OFF");
    }
    return;
  }

  // Step 2: Motor stays ON while IR senses paper.
  // When IR clears, begin 1.5-second continuous-clear verification.
  if (phase == WAIT_PULL) {
    if (!paperDetected) {
      phase = CONFIRM_CLEAR;
      phaseStarted = millis();
      Serial.println("IR CLEAR - WAIT 1500 ms");
    }
    return;
  }

  // Step 3: Any new IR detection resets the 1.5-second timer.
  // Only an uninterrupted clear interval stops the motor + marks success.
  if (phase == CONFIRM_CLEAR) {
    if (paperDetected) {
      phase = WAIT_PULL;
      Serial.println("IR BLOCKED AGAIN - RESET CLEAR TIMER");
    } else if (elapsed(phaseStarted, IR_CLEAR_CONFIRM_MS)) {
      completeTransaction(HYPER_OK);
      Serial.println("PAPER REMOVED - RELAY OFF - RESULT OK");
    }
  }
}

// ================= NODE STATUS =================

void sendStatus() {
  int16_t state = OFF;
  int16_t extra = 0;

  if (!storageOK) {
    state = FAULT;
    extra = 1;

  } else if (phase != IDLE) {
    state = HYPER_BUSY;
    extra = (int16_t)phase;

  } else if (!systemAllowed()) {
    state = OFF;

  } else if (paperDetected) {
    state = FAULT;
    extra = 3; // Outlet blocked

  } else {
    state = READY;
  }

  sendPacket(
    MASTER_ID,
    HYPER_STATUS,
    0,
    state,
    extra
  );
}

// ================= SETUP =================

void setup() {
  Serial.begin(115200);

  pinMode(IR_PIN, INPUT);

  irRaw = digitalRead(IR_PIN) == IR_ACTIVE_LEVEL;
  paperDetected = irRaw;
  irChangedAt = millis();

  // Preload the inactive level BEFORE changing the pin to OUTPUT.
  // For safe boot behavior, also use a hardware pull-up on active-LOW IN.
  digitalWrite(RELAY_PIN, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(RELAY_PIN, OUTPUT);
  stopMotor();

  storageOK = prefs.begin("hyperpaper", false);

  if (storageOK) {
    size_t size = prefs.getBytesLength("last");

    if (size == sizeof(journal)) {
      storageOK =
        prefs.getBytes(
          "last",
          &journal,
          sizeof(journal)
        ) == sizeof(journal);
    } else if (size != 0) {
      storageOK = false;
    }
  }

  if (!initializeRadio()) {
    Serial.println("ESP-NOW ERROR");
  }

  Serial.printf(
    "HyPER PAPER NODE %d READY\n",
    NODE_ID
  );

  Serial.println("12V DC MOTOR VIA RELAY + ONE OUTLET IR");
  Serial.println("WAIT IR -> PULL GENTLY -> CLEAR 1500ms -> MOTOR OFF");
}

// ================= LOOP =================

void loop() {
  updateIR();

  processPackets();

  updateFeed();

  if (elapsed(statusAt, 900)) {
    statusAt = millis();

    sendStatus();

    // Retry RESULT until Main acknowledges it.
    if (journal.id != 0 &&
        phase == IDLE &&
        !resultAcknowledged) {
      sendResult(journal.id, journal.result);
    }
  }

  delay(1);
}
