
/*
  HyPER MAIN ESP32 #1
  - 1 point = 1 reward
  - No quantity selection
  - One paper per selection
  - IR-confirmed paper removal
  - Keypad paper-error resolution
  - Two independent 16x2 LCDs
  - USB charging countdown (existing working behavior retained)
  - Passive buzzer PWM on GPIO17, immediate # STOP
  - ESP-NOW channel 1

  KEYPAD
  1 Short | 2 A4 | 3 Long
  4 Charging | 5 Status | 6 Home
  7 No paper (press twice during review)
  8 Paper received (press twice during review)
  9 Resume | 0 Status | * Home
  Press # = software STOP (immediate) | 9 = RESUME
*/

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <Wire.h>
#include <Keypad.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ================= CONFIGURATION =================

const uint8_t NODE_ID = 1;
const uint8_t CHANNEL = 1;
const uint32_t GROUP_MAGIC = 0x48595032;

const uint8_t LCD1_ADDR = 0x27;
const uint8_t LCD2_ADDR = 0x27;

const int LCD1_SDA = 21;
const int LCD1_SCL = 22;
const int LCD2_SDA = 18;
const int LCD2_SCL = 19;

const int RELAY_PIN = 16;
const int BUZZER_PIN = 4; // Passive buzzer PWM output; verify GPIO load first.
const uint32_t BUZZER_FREQUENCY_HZ = 2400;
const uint8_t BUZZER_PWM_CHANNEL = 7;
const uint8_t BUZZER_PWM_BITS = 8;
bool buzzerPWMReady = false;
const bool RELAY_ACTIVE_LOW = true;

// Keep FALSE until charging hardware is verified.
const bool ENABLE_CHARGING = true;

const uint32_t CHARGE_TIME_MS = 300000UL;
// Keep longer than the paper node's 35s motor safety timeout plus retries.
const uint32_t PAPER_TIMEOUT_MS = 130000UL; // 120s node hard limit + 10s message margin

const uint8_t CAN_POINTS = 1;
const uint8_t PET_POINTS = 1;
const uint8_t PAPER_COST = 1;
const uint8_t CHARGE_COST = 1;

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

// ================= LCD DRIVER =================

class HyperLCD {
private:
  TwoWire &bus;
  uint8_t address;
  bool connected = false;

  void pulse(uint8_t data) {
    bus.beginTransmission(address);
    bus.write(data | 0x08);
    bus.write(data | 0x0C);
    bus.write(data | 0x08);

    if (bus.endTransmission() != 0) {
      connected = false;
    }
  }

  void sendNibble(uint8_t value, uint8_t mode) {
    pulse((value & 0xF0) | mode);
  }

  void sendByte(uint8_t value, uint8_t mode) {
    if (!connected) return;

    sendNibble(value, mode);
    sendNibble(value << 4, mode);
    delayMicroseconds(50);
  }

public:
  HyperLCD(TwoWire &wireBus, uint8_t addr)
    : bus(wireBus), address(addr) {}

  bool begin() {
    bus.beginTransmission(address);
    connected = (bus.endTransmission() == 0);

    if (!connected) return false;

    delay(50);

    sendNibble(0x30, 0);
    delay(5);
    sendNibble(0x30, 0);
    delayMicroseconds(150);
    sendNibble(0x30, 0);
    sendNibble(0x20, 0);

    sendByte(0x28, 0);
    sendByte(0x08, 0);
    sendByte(0x01, 0);
    delay(3);
    sendByte(0x06, 0);
    sendByte(0x0C, 0);

    return connected;
  }

  void setCursor(uint8_t col, uint8_t row) {
    sendByte(0x80 | (row ? 0x40 : 0x00) | col, 0);
  }

  void printText(const String &text) {
    for (size_t i = 0; i < text.length(); i++) {
      sendByte((uint8_t)text[i], 1);
    }
  }

  bool ok() {
    return connected;
  }
};

HyperLCD lcd1(Wire, LCD1_ADDR);
HyperLCD lcd2(Wire1, LCD2_ADDR);

bool lcd1OK = false;
bool lcd2OK = false;

String lcdCache[2][2];

// ================= KEYPAD =================

char keyMap[4][3] = {
  {'1', '2', '3'},
  {'4', '5', '6'},
  {'7', '8', '9'},
  {'*', '0', '#'}
};

byte rowPins[4] = {13, 14, 27, 26};
byte colPins[3] = {25, 33, 32};

Keypad keypad = Keypad(
  makeKeymap(keyMap),
  rowPins,
  colPins,
  4,
  3
);

// ================= NONVOLATILE STORAGE =================

Preferences prefs;

struct Ledger {
  uint32_t points = 0;
  uint32_t lastCan = 0;
  uint32_t lastPet = 0;
  uint32_t pending = 0;
  uint8_t node = 0;
  uint8_t cost = 0;
};

Ledger ledger;

bool storageOK = false;

struct NodeStatus {
  uint32_t lastSeen = 0;
  int16_t state = OFF;
  int16_t extra = 0;
  bool heard = false;
};

NodeStatus nodes[7];

// ================= SYSTEM STATES =================

bool stopped = false;
bool review = false;
bool charging = false;
bool dispensing = false;

bool showStatus = false;

uint32_t chargingStarted = 0;
bool paperPullCueSent = false;
uint32_t dispensingStarted = 0;
uint32_t retryAt = 0;
uint32_t statusAt = 0;
uint32_t lcdAt = 0;

String notice = "SYSTEM STARTING";
uint32_t noticeAt = 0;

char confirmKey = 0;
uint32_t confirmAt = 0;
uint32_t confirmTransaction = 0;

String serialBuffer;

// ================= NON-BLOCKING PASSIVE BUZZER =================
// PWM tone for a passive piezo buzzer. Does not block keypad, LCD or ESP-NOW.
// IMPORTANT: A bare two-pin buzzer may be magnetic rather than piezo.
// Direct GPIO drive is only safe if its actual current draw is within GPIO limits.
enum BuzzerSound : uint8_t {
  SOUND_BOOT, SOUND_CREDIT, SOUND_PAPER_START, SOUND_PAPER_READY,
  SOUND_PAPER_DONE, SOUND_CHARGE_START, SOUND_CHARGE_DONE,
  SOUND_STOP, SOUND_RESUME, SOUND_ERROR
};

struct SoundPattern { uint16_t onMs; uint16_t offMs; uint8_t pulses; };
SoundPattern buzzerPattern = {0, 0, 0};
uint8_t buzzerPulsesDone = 0;
uint32_t buzzerChangedAt = 0;
bool buzzerOn = false;

bool beginBuzzerPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(BUZZER_PIN, BUZZER_FREQUENCY_HZ, BUZZER_PWM_BITS);
#else
  if (ledcSetup(BUZZER_PWM_CHANNEL, BUZZER_FREQUENCY_HZ, BUZZER_PWM_BITS) == 0)
    return false;
  ledcAttachPin(BUZZER_PIN, BUZZER_PWM_CHANNEL);
  return true;
#endif
}

void buzzerTone(bool on) {
  if (!buzzerPWMReady) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(BUZZER_PIN, on ? BUZZER_FREQUENCY_HZ : 0);
#else
  ledcWriteTone(BUZZER_PWM_CHANNEL, on ? BUZZER_FREQUENCY_HZ : 0);
#endif
}

void buzzerOff() {
  buzzerTone(false);
  buzzerOn = false;
}

void sound(BuzzerSound event) {
  switch (event) {
    case SOUND_BOOT:         buzzerPattern = {100, 100, 2}; break;
    case SOUND_CREDIT:       buzzerPattern = {115, 85, 2}; break;
    case SOUND_PAPER_START:  buzzerPattern = {180, 0, 1}; break;
    case SOUND_PAPER_READY:  buzzerPattern = {65, 0, 1}; break;
    case SOUND_PAPER_DONE:   buzzerPattern = {110, 90, 3}; break;
    case SOUND_CHARGE_START: buzzerPattern = {160, 100, 2}; break;
    case SOUND_CHARGE_DONE:  buzzerPattern = {130, 90, 3}; break;
    case SOUND_STOP:         buzzerPattern = {520, 0, 1}; break;
    case SOUND_RESUME:       buzzerPattern = {90, 75, 2}; break;
    case SOUND_ERROR:        buzzerPattern = {260, 140, 2}; break;
  }
  buzzerPulsesDone = 0;
  buzzerChangedAt = millis();
  buzzerOn = true;
  buzzerTone(true);
}

void updateBuzzer() {
  if (!buzzerPattern.pulses) return;
  uint32_t now = millis();
  if (buzzerOn) {
    if ((uint32_t)(now - buzzerChangedAt) >= buzzerPattern.onMs) {
      buzzerOff();
      buzzerChangedAt = now;
      buzzerPulsesDone++;
      if (buzzerPulsesDone >= buzzerPattern.pulses)
        buzzerPattern.pulses = 0;
    }
  } else if ((uint32_t)(now - buzzerChangedAt) >= buzzerPattern.offMs) {
    buzzerOn = true;
    buzzerChangedAt = now;
    buzzerTone(true);
  }
}

// ================= HELPERS =================

bool elapsed(uint32_t start, uint32_t period) {
  return (uint32_t)(millis() - start) >= period;
}

void message(const String &text) {
  notice = text;
  noticeAt = millis();

  Serial.println(text);
}

void relayOutput(bool on) {
  digitalWrite(
    RELAY_PIN,
    (on == RELAY_ACTIVE_LOW) ? LOW : HIGH
  );
}

bool saveLedger() {
  if (!storageOK) return false;

  if (prefs.putBytes(
        "ledger",
        &ledger,
        sizeof(ledger)
      ) != sizeof(ledger)) {

    storageOK = false;
    message("STORAGE ERROR");
    return false;
  }

  return true;
}

bool nodeOnline(uint8_t id) {
  if (id < 2 || id > 6) return false;

  return nodes[id].heard &&
         !elapsed(nodes[id].lastSeen, 3500);
}

bool systemAllowed() {
  return !stopped && radioReady && storageOK;
}

// ================= ESP-NOW =================

void queuePacket(const uint8_t *data, int length) {
  if (length != sizeof(Packet) || inbox == nullptr) return;

  Packet p;
  memcpy(&p, data, sizeof(p));

  if (p.magic != GROUP_MAGIC) return;
  if (p.version != 1) return;
  if (p.src < 2 || p.src > 6) return;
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
  uint32_t id = 0,
  int16_t value = 0,
  int16_t extra = 0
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

  Serial.print("MAIN MAC: ");
  Serial.println(WiFi.macAddress());

  return true;
}

// ================= PAPER TRANSACTIONS =================

String paperName(uint8_t node) {
  if (node == 2) return "SHORT PAPER";
  if (node == 3) return "LONG PAPER";
  if (node == 4) return "A4 PAPER";
  return "PAPER";
}

void finishPaper(bool success) {
  if (!ledger.pending) return;

  uint8_t oldNode = ledger.node;
  uint32_t oldID = ledger.pending;

  if (success && ledger.points >= ledger.cost) {
    ledger.points -= ledger.cost;
  } else if (success) {
    // Unexpected balance mismatch: stop for review.
    review = true;
    stopped = true;
    dispensing = false;
    message("CREDIT ERROR");
    return;
  }

  ledger.pending = 0;
  ledger.node = 0;
  ledger.cost = 0;

  if (!saveLedger()) {
    stopped = true;
    message("STORAGE ERROR");
    return;
  }

  sendPacket(oldNode, SERVICE_CLEAR, oldID);

  dispensing = false;
  review = false;

  confirmKey = 0;
  confirmTransaction = 0;

  paperPullCueSent = false;
  sound(success ? SOUND_PAPER_DONE : SOUND_ERROR);
  message(
    success ?
    "PAPER DELIVERED" :
    "NO POINT DEDUCTED"
  );
}

void requestPaper(uint8_t node) {
  if (!systemAllowed()) {
    message("SYSTEM STOPPED");
    return;
  }

  if (charging || ledger.pending) {
    message("SYSTEM BUSY");
    return;
  }

  if (ledger.points < PAPER_COST) {
    message("INSUFFICIENT PTS");
    return;
  }

  if (!nodeOnline(node)) {
    message("PAPER OFFLINE");
    return;
  }

  if (nodes[node].state != READY) {
    message("PAPER NOT READY");
    return;
  }

  uint32_t id = esp_random();
  if (id == 0) id = 1;

  ledger.pending = id;
  ledger.node = node;
  ledger.cost = PAPER_COST;

  if (!saveLedger()) {
    stopped = true;
    return;
  }

  dispensing = true;
  review = false;
  paperPullCueSent = false;

  dispensingStarted = millis();
  retryAt = millis();

  sendPacket(node, DISPENSE, ledger.pending);

  sound(SOUND_PAPER_START);
  message("DISPENSING PAPER");
}

void handlePacket() {
  if (inbox == nullptr) return;

  Packet p;

  while (xQueueReceive(inbox, &p, 0) == pdTRUE) {

    if (p.kind == HYPER_STATUS) {
      // One cue as soon as the outlet IR sees the selected paper.
      if (ledger.pending && dispensing && !stopped &&
          p.src == ledger.node && p.value == HYPER_BUSY &&
          (p.extra == 2 || p.extra == 3) && !paperPullCueSent) {
        paperPullCueSent = true;
        sound(SOUND_PAPER_READY);
      }
      nodes[p.src].lastSeen = millis();
      nodes[p.src].state = p.value;
      nodes[p.src].extra = p.extra;
      nodes[p.src].heard = true;
      continue;
    }

    if (p.kind == DEPOSIT &&
        (p.src == 5 || p.src == 6) &&
        p.id != 0) {

      if (!storageOK) continue;

      uint32_t previousID =
        (p.src == 5) ?
        ledger.lastCan : ledger.lastPet;

      if (previousID == p.id) {
        sendPacket(p.src, DEPOSIT_ACK, p.id);
        continue;
      }

      if (!systemAllowed()) continue;

      if (p.src == 5) {
        ledger.lastCan = p.id;
        ledger.points += CAN_POINTS;
      } else {
        ledger.lastPet = p.id;
        ledger.points += PET_POINTS;
      }

      if (saveLedger()) {
        sendPacket(p.src, DEPOSIT_ACK, p.id);

        sound(SOUND_CREDIT); // Only on persisted, non-duplicate credit.
        message(
          p.src == 5 ?
          "TIN CAN ACCEPTED" :
          "PET ACCEPTED"
        );
      }

      continue;
    }

    if (p.kind == RESULT &&
        ledger.pending != 0 &&
        p.src == ledger.node &&
        p.id == ledger.pending) {

      if (stopped) {
        review = true;
        dispensing = false;
        message("CHECK PAPER");
      } else if (p.value == HYPER_OK) {
        // The outlet IR confirmed paper removal.
        finishPaper(true);
      } else if (p.value == REFUSED) {
        finishPaper(false);
      } else {
        // NO_FEED or UNCERTAIN.
        review = true;
        dispensing = false;
        sound(SOUND_ERROR);
        message("CHECK PAPER");
      }
    }
  }
}

// ================= PAPER ERROR RESOLUTION =================

void resolvePaperKey(char key) {
  if (!ledger.pending) {
    message("NO PENDING PAPER");
    return;
  }

  if (!review && !stopped) {
    message("PLEASE WAIT");
    return;
  }

  if (confirmKey == key &&
      confirmTransaction == ledger.pending &&
      !elapsed(confirmAt, 8000)) {

    confirmKey = 0;
    finishPaper(key == '8');
    return;
  }

  confirmKey = key;
  confirmTransaction = ledger.pending;
  confirmAt = millis();

  if (key == '7') {
    message("PRESS 7 AGAIN");
  } else {
    message("PRESS 8 AGAIN");
  }
}

// ================= SYSTEM CONTROL =================

void stopSystem() {
  if (stopped) return;

  stopped = true;
  sound(SOUND_STOP);

  if (charging) {
    charging = false;
    relayOutput(false);
  }

  if (ledger.pending) {
    review = true;
    dispensing = false;
  }

  sendPacket(0, HEARTBEAT, 0, 0);

  message("SYSTEM STOPPED");
}

void resumeSystem() {
  if (ledger.pending) {
    message("RESOLVE PAPER");
    return;
  }

  if (!storageOK || !radioReady) {
    message("SYSTEM ERROR");
    return;
  }

  stopped = false;
  review = false;
  dispensing = false;

  sound(SOUND_RESUME);
  message("SYSTEM RESUMED");
}

// ================= CHARGING =================

void startCharging() {
  if (!ENABLE_CHARGING) {
    message("CHARGING DISABLED");
    return;
  }

  if (!systemAllowed() ||
      charging ||
      ledger.pending) {
    message("SYSTEM BUSY");
    return;
  }

  if (ledger.points < CHARGE_COST) {
    message("INSUFFICIENT PTS");
    return;
  }

  ledger.points -= CHARGE_COST;

  if (!saveLedger()) {
    stopped = true;
    return;
  }

  charging = true;
  chargingStarted = millis();

  relayOutput(true);

  sound(SOUND_CHARGE_START);
  message("CHARGING STARTED");
}

void updateCharging() {
  if (!charging) return;

  if (stopped ||
      elapsed(chargingStarted, CHARGE_TIME_MS)) {

    charging = false;
    relayOutput(false);

    if (!stopped) sound(SOUND_CHARGE_DONE);
    message("CHARGING ENDED");
  }
}

// ================= KEYPAD =================

void handleKey(char key) {
  if (key == '7' || key == '8') {
    resolvePaperKey(key);
    return;
  }

  if (key == '9') {
    resumeSystem();
    return;
  }

  if (key == '5' || key == '0') {
    showStatus = true;
    message("PAPER STATUS");
    return;
  }

  if (key == '6' || key == '*') {
    showStatus = false;
    message("HOME");
    return;
  }

  if (key == '1') {
    requestPaper(2);
    return;
  }

  if (key == '2') {
    requestPaper(4);
    return;
  }

  if (key == '3') {
    requestPaper(3);
    return;
  }

  if (key == '4') {
    startCharging();
    return;
  }
}

void updateKeypad() {
  if (!keypad.getKeys()) return;

  for (int i = 0; i < LIST_MAX; i++) {
    if (!keypad.key[i].stateChanged) continue;

    char key = keypad.key[i].kchar;

    if (key == '#') {
      if (keypad.key[i].kstate == PRESSED) {
        stopSystem(); // Instant software STOP; no 1.8s hold needed.
      }
    } else if (keypad.key[i].kstate == PRESSED) {
      handleKey(key);
    }
  }
}

// ================= PAPER STATUS =================

String paperState(uint8_t id) {
  if (!nodeOnline(id)) return "OF";

  if (nodes[id].state == READY) return "OK";
  if (nodes[id].state == HYPER_BUSY) return "BS";

  if (nodes[id].state == FAULT) {
    if (nodes[id].extra == 2) return "NO";
    if (nodes[id].extra == 3) return "BL";
    return "ER";
  }

  return "OF";
}

String allPaperStatus() {
  return "S:" + paperState(2) +
         " A4:" + paperState(4) +
         " L:" + paperState(3);
}

// ================= LCD DISPLAY =================

void displayLine(
  uint8_t display,
  uint8_t row,
  String text
) {
  text = text.substring(0, 16);

  while (text.length() < 16) {
    text += ' ';
  }

  uint8_t index = display - 1;

  if (lcdCache[index][row] == text) return;

  lcdCache[index][row] = text;

  if (display == 1 && lcd1OK) {
    lcd1.setCursor(0, row);
    lcd1.printText(text);
  }

  if (display == 2 && lcd2OK) {
    lcd2.setCursor(0, row);
    lcd2.printText(text);
  }
}

void updateLCD() {
  String l1a = "";
  String l1b = "";
  String l2a = "";
  String l2b = "";

  bool noticeRecent = !elapsed(noticeAt, 3000);

  if (!storageOK) {
    l1a = "STORAGE ERROR";
    l1b = "SERVICE REQUIRED";
    l2a = "HyPER RECYCLING";
    l2b = "SYSTEM FAULT";

  } else if (ledger.pending && (review || stopped)) {
    l1a = "CHECK PAPER";
    l1b = "PAPER RECEIVED?";
    l2a = "MANUAL REVIEW";

    if (confirmKey == '7' && !elapsed(confirmAt, 8000)) {
      l2b = "CONFIRM NO PAPER";
    } else if (
      confirmKey == '8' && !elapsed(confirmAt, 8000)
    ) {
      l2b = "CONFIRM RECEIVED";
    } else {
      l2b = "AWAIT CONFIRM";
    }

  } else if (stopped) {
    l1a = "SYSTEM STOPPED";
    l1b = "SERVICE MODE";
    l2a = "HyPER RECYCLING";
    l2b = "SYSTEM PAUSED";

  } else if (ledger.pending) {
    l1a = paperName(ledger.node);
    l2a = "PAPER REWARD";
    // Paper node HYPER_BUSY extra: 1=feed to IR, 2=waiting
    // for pull, 3=verifying IR-clear for 1.5 seconds.
    if (nodeOnline(ledger.node) &&
        nodes[ledger.node].state == HYPER_BUSY &&
        (nodes[ledger.node].extra == 2 ||
         nodes[ledger.node].extra == 3)) {
      l1a = "PULL PAPER";
      l1b = "GENTLY";
      l2a = paperName(ledger.node);
      l2b = "MOTOR RUNNING";
    } else {
      l1b = "DISPENSING...";
      l2b = "PLEASE WAIT";
    }

  } else if (charging) {
    uint32_t elapsedMs = millis() - chargingStarted;
    uint32_t remainingMs =
      elapsedMs >= CHARGE_TIME_MS ?
      0 : CHARGE_TIME_MS - elapsedMs;

    uint32_t secondsLeft = (remainingMs + 999) / 1000;

    char timer[17];
    snprintf(
      timer,
      sizeof(timer),
      "TIME LEFT %02lu:%02lu",
      (unsigned long)(secondsLeft / 60),
      (unsigned long)(secondsLeft % 60)
    );

    l1a = "CREDITS: " + String(ledger.points);
    l1b = "CHARGING ACTIVE";
    l2a = "USB CHARGING";
    l2b = String(timer);

  } else if (showStatus) {
    l1a = "PAPER DISPENSERS";
    l1b = "CREDITS: " + String(ledger.points);
    l2a = "PAPER STATUS";
    l2b = allPaperStatus();

  } else {
    l1a = "CREDITS: " + String(ledger.points);
    l2a = "HyPER RECYCLING";

    if (noticeRecent &&
        (notice == "INSUFFICIENT PTS" ||
         notice == "PAPER NOT READY" ||
         notice == "PAPER OFFLINE" ||
         notice == "PAPER DELIVERED" ||
         notice == "NO POINT DEDUCTED" ||
         notice == "TIN CAN ACCEPTED" ||
         notice == "PET ACCEPTED" ||
         notice == "CHARGING DISABLED")) {

      l1b = notice;
    } else {
      l1b = "INSERT CAN / PET";
    }

    if (!nodeOnline(5) || !nodeOnline(6)) {
      l2b = "SORTING OFFLINE";
    } else if (nodes[5].state == FULL) {
      l2b = "CAN BIN FULL";
    } else if (nodes[6].state == FULL) {
      l2b = "PET BIN FULL";
    } else if (
      nodes[5].state == FAULT ||
      nodes[6].state == FAULT
    ) {
      l2b = "SORTING FAULT";
    } else if (nodes[5].state != READY ||
               nodes[6].state != READY) {
      l2b = "SORTING ACTIVE";
    } else {
      l2b = "SYSTEM READY";
    }
  }

  displayLine(1, 0, l1a);
  displayLine(1, 1, l1b);
  displayLine(2, 0, l2a);
  displayLine(2, 1, l2b);
}

// ================= SERIAL COMMANDS =================

void handleSerial(String command) {
  command.trim();

  if (command == "STATUS") {
    Serial.printf(
      "points=%lu pending=%lu review=%d stop=%d\n",
      (unsigned long)ledger.points,
      (unsigned long)ledger.pending,
      review,
      stopped
    );

    for (int i = 2; i <= 6; i++) {
      Serial.printf(
        "node %d online=%d state=%d extra=%d\n",
        i,
        nodeOnline(i),
        nodes[i].state,
        nodes[i].extra
      );
    }

  } else if (command == "RESUME") {
    resumeSystem();

  } else if (command == "RESOLVE NO") {
    if (ledger.pending && (review || stopped))
      finishPaper(false);

  } else if (command == "RESOLVE PAID") {
    if (ledger.pending && (review || stopped))
      finishPaper(true);

  } else if (
    command.startsWith("TEST POINTS ") &&
    !ledger.pending &&
    !charging
  ) {
    long points = command.substring(12).toInt();

    if (points >= 0 && points <= 10000) {
      ledger.points = points;
      saveLedger();
      message("TEST POINTS SET");
    }
  }
}

// ================= SETUP =================

void setup() {
  Serial.begin(115200);

  pinMode(RELAY_PIN, OUTPUT);
  relayOutput(false);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  buzzerPWMReady = beginBuzzerPWM();
  buzzerOff();
  if (!buzzerPWMReady) Serial.println("BUZZER PWM INIT FAILED");

  keypad.setDebounceTime(60);
  keypad.setHoldTime(1800);












  

  bool bus1 = Wire.begin(
    LCD1_SDA, LCD1_SCL, 100000
  );

  bool bus2 = Wire1.begin(
    LCD2_SDA, LCD2_SCL, 100000
  );

  Wire.setTimeOut(30);
  Wire1.setTimeOut(30);

  lcd1OK = bus1 && lcd1.begin();
  lcd2OK = bus2 && lcd2.begin();

  Serial.printf(
    "LCD1=%d LCD2=%d\n",
    lcd1OK,
    lcd2OK
  );

  storageOK = prefs.begin("hypermain", false);

  if (storageOK) {
    size_t length = prefs.getBytesLength("ledger");

    if (length == sizeof(ledger)) {
      storageOK =
        prefs.getBytes(
          "ledger", &ledger, sizeof(ledger)
        ) == sizeof(ledger);
    } else if (length != 0) {
      storageOK = false;
    }
  }

  // A paper transaction must be reviewed after reboot.
  if (ledger.pending != 0) {
    stopped = true;
    review = true;
  }

  if (!initializeRadio()) {
    message("ESP-NOW ERROR");
  }

  sound(SOUND_BOOT);
  Serial.println("HyPER MAIN READY");
  Serial.println(
    "Keys: 1 Short, 2 A4, 3 Long, 4 Charge"
  );
  Serial.println(
    "5 Status, 7 No, 8 Received, 9 Resume"
  );
  Serial.println(
    "Commands: STATUS, RESUME, RESOLVE NO, RESOLVE PAID"
  );
}

// ================= LOOP =================

void loop() {
  handlePacket();

  updateKeypad();
  updateBuzzer();

  if (elapsed(statusAt, 400)) {
    statusAt = millis();

    sendPacket(
      0,
      HEARTBEAT,
      0,
      systemAllowed() ? 1 : 0
    );
  }

  if (ledger.pending &&
      dispensing &&
      !review &&
      !stopped) {

    if (elapsed(dispensingStarted, PAPER_TIMEOUT_MS)) {
      dispensing = false;
      review = true;
      sound(SOUND_ERROR);
      message("CHECK PAPER");

    } else if (elapsed(retryAt, 600)) {
      retryAt = millis();

      sendPacket(
        ledger.node,
        DISPENSE,
        ledger.pending
      );
    }
  }

  updateCharging();

  while (Serial.available()) {
    char character = Serial.read();

    if (character == '\n') {
      handleSerial(serialBuffer);
      serialBuffer = "";

    } else if (
      character != '\r' &&
      serialBuffer.length() < 100
    ) {
      serialBuffer += character;
    }
  }

  if (elapsed(lcdAt, 300)) {
    lcdAt = millis();
    updateLCD();
  }

  delay(2);
}


