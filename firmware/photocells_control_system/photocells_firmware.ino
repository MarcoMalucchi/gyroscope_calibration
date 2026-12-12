/*
  Photocell acquisition firmware for Arduino Nano ESP32.
  Libraries: ArduinoBLE, SD and SPI. Board: Arduino Nano ESP32.

  Set BATTERY_DIVIDER_GAIN to (Rtop + Rbottom) / Rbottom before use.
  All other provisional settings are collected below. LOW means button pressed.
  Motor operation is manual. SAFETY_STOPPED stops acquisition only.

  BLE protocol v1, little endian, 20-byte writes WITH RESPONSE:
    byte 0 opcode; unused bytes must be zero.
    1 START: u32 acquisition ID @1, u32 duration ms @5,
             u32 settling ms @9, u32 entered motor millivolts @13.
    2 SET_TIME: u64 computer Unix milliseconds @1 (accepted in READY).
    3 GET_STATUS; 4 STOP_ACQUISITION; 5 SAFETY_STOP;
    6 CLEAR_STOP; 7 END_SESSION.
  Subscribe to status and data before START. Repeated START for the most
  recently accepted acquisition ID does not create another acquisition.
  IDs must be nonzero and strictly increasing during one firmware boot.

  UUID prefix: 8d317100-8b5c-4c70-9a5c-335a8fc00000 (service).
  Last four digits: 0001 commands, 0002 status, 0003 data, 0004 metadata.

  STATUS (20 bytes, readable/notifiable):
    u8 version @0; u8 state @1; u8 stop reason @2; u8 reply @3;
    u32 acquisition ID @4; u32 captured edges @8; u32 lost edges @12;
    u16 battery mV @16 (65535 = unknown); u8 flags @18; reserved @19.
    flags: bit0 battery warning, bit1 SD healthy, bit2 BLE gaps,
           bit3 battery configured, bit4 UTC supplied.
    reply: 0 state/status, 1 accepted, 2 duplicate START,
           3 bad command, 4 wrong state, 5 bad argument, 6 not subscribed.
  GET_STATUS is a snapshot; read metadata for the active/last acquisition.

  DATA and SD records are identical 20-byte frames:
    u8 type @0; u32 sequence @1; u64 boot-relative microseconds @5;
    u8 value @13; u32 acquisition ID @14; u16 CRC16-CCITT @18.
    CRC covers bytes 0..17, initial value 0xffff, polynomial 0x1021.
    type 0x10 EDGE: sequence starts at 1, value 1=rising, 0=falling.
    type 0x11 BEGIN: sequence=0, timestamp=actual acquisition start.
    type 0x12 END: sequence=total captured edges, value=stop reason,
                   timestamp=instant capture was disabled.
    type 0x13 SUMMARY: sequence=lost edges, timestamp=BLE-unconfirmed
                       record count (counter, NOT a time), value=SD failure.
  BLE notifications have no application-level acknowledgement. Complete SD
  records are the recovery source. Sequence/CRC checks expose gaps/corruption.

  SD file: one UTF-8 JSON header line terminated by LF, followed by frames.
  Header is also available on metadata characteristic (long GATT read).
  File names are allocated without overwriting existing files.
  UTC is an approximate computer-provided anchor; measurement timing uses
  the monotonic Arduino clock. Hole/revolution IDs are derived in Python.
  Partial pulses at start/end remain raw edge records.
  A missing END/SUMMARY means incomplete finalisation (e.g. power loss).

  Normal stop -> READY. Safety stop -> latched SAFETY_STOPPED.
  BLE loss -> SD recording continues. END_SESSION -> READY, BLE stays on.
  No optical events is a valid observation and does not stop acquisition.
  Capture during SETTLING is disabled in this version.
*/

#include <ArduinoBLE.h>
#include <SPI.h>
#include <SD.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <math.h>

const int PHOTO_PIN = A5;
const int BUT_PIN = A1;
const int LED_PIN = A2;
const int SUPPLY_PIN = A7;
const int CS_SD_PIN = D8;
// Nano ESP32 default SPI: D11 MOSI, D12 MISO, D13 SCK.

// REQUIRED: enter the installed divider's actual gain. Zero inhibits START.
constexpr float BATTERY_DIVIDER_GAIN = 0.0f;
constexpr float BATTERY_CALIBRATION = 1.0f;
// Provisional operational thresholds, to verify with the actual battery/load.
constexpr float BATTERY_WARNING_V = 8.2f;
constexpr float BATTERY_STOP_V = 7.8f;
constexpr float BATTERY_ABSOLUTE_MIN_V = 7.5f;
constexpr float BATTERY_RECOVERY_V = 8.0f;
constexpr uint32_t BATTERY_SAMPLE_MS = 100;
constexpr uint32_t BATTERY_LOW_HOLD_MS = 300;
constexpr uint32_t SD_FLUSH_MS = 1000;
constexpr uint32_t MAX_ACQUISITION_MS = 24UL * 60 * 60 * 1000;
// INPUT_PULLUP supports the supplied button-to-ground circuit.
constexpr uint32_t BUTTON_RELEASE_MS = 50;
constexpr size_t BUFFER_SIZE = 2048;
constexpr size_t FRAME_SIZE = 20;

enum class SystemState : uint8_t {
  INITIALIZING, READY, SETTLING, MEASURING, STOPPING, SAFETY_STOPPED
};
enum class StopReason : uint8_t {
  NONE, DURATION_ELAPSED, USER_STOP, SESSION_ENDED, BUTTON_PRESSED,
  LOW_BATTERY, SD_FAILURE, BUFFER_OVERFLOW, USER_SAFETY_STOP,
  CONFIGURATION_ERROR, BLE_INITIALIZATION_FAILURE
};

struct EdgeEvent {
  uint64_t timestamp;
  uint32_t sequence;
  uint8_t level;
};

SystemState systemState = SystemState::INITIALIZING;
StopReason stopReason = StopReason::NONE;
BLEService acquisitionService("8d317100-8b5c-4c70-9a5c-335a8fc00000");
BLECharacteristic commandCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00001", BLEWrite, 20, true);
BLECharacteristic statusCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00002", BLERead | BLENotify, 20, true);
BLECharacteristic dataCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00003", BLENotify, 20, true);
BLECharacteristic metadataCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00004", BLERead, 512);

portMUX_TYPE captureMutex = portMUX_INITIALIZER_UNLOCKED;
EdgeEvent eventBuffer[BUFFER_SIZE];
volatile size_t writeIndex = 0;
volatile size_t readIndex = 0;
volatile bool captureEnabled = false;
volatile uint32_t capturedEdges = 0;
volatile uint32_t lostEdges = 0;
uint32_t bleUnconfirmed = 0;
uint32_t acquisitionId = 0;
uint32_t lastAcceptedId = 0;
uint32_t durationMs = 0;
uint32_t settlingMs = 0;
uint32_t motorMillivolts = 0;
uint32_t bootId = 0;
uint64_t stateEnteredUs = 0;
uint64_t measurementStartUs = 0;
uint64_t captureStopUs = 0;
uint64_t utcAnchorMs = 0;
uint64_t utcAnchorUs = 0;
bool utcSet = false;
bool bleReady = false;
bool sdHealthy = false;
bool fileOpen = false;
bool safetyLatched = false;
bool buttonPressed = false;
bool batteryWarning = false;
float batteryVolts = NAN;
uint32_t lastBatteryMs = 0;
uint32_t lowBatterySinceMs = 0;
bool lowBatteryPending = false;
uint32_t lastFlushMs = 0;
uint32_t lastStatusMs = 0;
uint32_t buttonHighSinceMs = 0;
bool buttonReleasePending = false;
File acquisitionFile;
char metadata[512] = "{}";

uint64_t NowUs() { return static_cast<uint64_t>(esp_timer_get_time()); }

void PutInteger(uint8_t* output, uint64_t value, size_t count) {
  for (size_t i = 0; i < count; ++i) output[i] = (value >> (8 * i)) & 0xff;
}

uint64_t GetInteger(const uint8_t* input, size_t count) {
  uint64_t value = 0;
  for (size_t i = 0; i < count; ++i) value |= uint64_t(input[i]) << (8 * i);
  return value;
}

uint16_t FrameCRC(const uint8_t* input) {
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < 18; ++i) {
    crc ^= uint16_t(input[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
  }
  return crc;
}

void BuildFrame(uint8_t* frame, uint8_t type, uint32_t sequence,
                uint64_t timestamp, uint8_t value) {
  memset(frame, 0, FRAME_SIZE);
  frame[0] = type;
  PutInteger(frame + 1, sequence, 4);
  PutInteger(frame + 5, timestamp, 8);
  frame[13] = value;
  PutInteger(frame + 14, acquisitionId, 4);
  PutInteger(frame + 18, FrameCRC(frame), 2);
}

void PhotocellISR() {
  const uint64_t timestamp = NowUs();
  const uint8_t level = digitalRead(PHOTO_PIN) == HIGH ? 1 : 0;
  portENTER_CRITICAL_ISR(&captureMutex);
  if (captureEnabled && timestamp - measurementStartUs >= uint64_t(durationMs) * 1000) {
    captureEnabled = false;
    captureStopUs = measurementStartUs + uint64_t(durationMs) * 1000;
  }
  if (captureEnabled) {
    const uint32_t sequence = ++capturedEdges;
    const size_t nextIndex = (writeIndex + 1) % BUFFER_SIZE;
    if (nextIndex == readIndex) {
      ++lostEdges;
      captureEnabled = false;
      captureStopUs = timestamp;
    } else {
      eventBuffer[writeIndex] = {timestamp, sequence, level};
      writeIndex = nextIndex;
    }
  }
  portEXIT_CRITICAL_ISR(&captureMutex);
}

void PublishStatus(uint8_t reply = 0) {
  uint8_t status[20] = {};

  status[0] = 1;
  status[1] = static_cast<uint8_t>(systemState);
  status[2] = static_cast<uint8_t>(stopReason);
  status[3] = reply;

  PutInteger(status + 4, acquisitionId, 4);

  portENTER_CRITICAL(&captureMutex);
  uint32_t localCapturedEdges = capturedEdges;
  uint32_t localLostEdges = lostEdges;
  portEXIT_CRITICAL(&captureMutex);

  PutInteger(status + 8, localCapturedEdges, 4);
  PutInteger(status + 12, localLostEdges, 4);

  const uint16_t millivolts = isfinite(batteryVolts)
    ? static_cast<uint16_t>(constrain(batteryVolts * 1000, 0.0f, 65534.0f)) : 65535;
  PutInteger(status + 16, millivolts, 2);
  
  status[18] = (batteryWarning ? 1 : 0) | (sdHealthy ? 2 : 0)
    | (bleUnconfirmed ? 4 : 0) | (BATTERY_DIVIDER_GAIN > 0 ? 8 : 0)
    | (utcSet ? 16 : 0);
  if (bleReady) statusCharacteristic.writeValue(status, sizeof(status));
}

void ChangeState(SystemState nextState) {
  systemState = nextState;
  stateEnteredUs = NowUs();
  PublishStatus();
}

void RequestStop(StopReason reason, bool safety) {
  safetyLatched = safetyLatched || safety;
  if (systemState == SystemState::SAFETY_STOPPED) return;
  if (systemState == SystemState::STOPPING) {
    if (safety && (stopReason == StopReason::DURATION_ELAPSED
        || stopReason == StopReason::USER_STOP || stopReason == StopReason::SESSION_ENDED)) {
      stopReason = reason;
    }
    return;
  }
  stopReason = reason;
  portENTER_CRITICAL(&captureMutex);
  if (reason == StopReason::DURATION_ELAPSED) {
    captureStopUs = measurementStartUs + uint64_t(durationMs) * 1000;
  } else if (captureEnabled || !captureStopUs) {
    captureStopUs = NowUs();
  }
  captureEnabled = false;
  portEXIT_CRITICAL(&captureMutex);
  ChangeState(SystemState::STOPPING);
}

bool WriteSD(const uint8_t* bytes, size_t count) {
  if (!fileOpen || !sdHealthy) return false;
  if (acquisitionFile.write(bytes, count) != count || acquisitionFile.getWriteError()) {
    sdHealthy = false;
    RequestStop(StopReason::SD_FAILURE, true);
    return false;
  }
  return true;
}

void TransmitFrame(const uint8_t* frame) {
  if (!bleReady || !BLE.connected() || !dataCharacteristic.subscribed()
      || !dataCharacteristic.writeValue(frame, FRAME_SIZE)) {
    ++bleUnconfirmed;
  }
}

void ButtonController() {
  const uint32_t now = millis();
  if (digitalRead(BUT_PIN) == LOW) {
    buttonPressed = true;
    buttonReleasePending = false;
    RequestStop(StopReason::BUTTON_PRESSED, true);
  } else if (buttonPressed) {
    if (!buttonReleasePending) {
      buttonReleasePending = true;
      buttonHighSinceMs = now;
    }
    if (now - buttonHighSinceMs >= BUTTON_RELEASE_MS) buttonPressed = false;
  }
}

void SupplyController(bool force = false) {
  const uint32_t now = millis();
  if (!force && now - lastBatteryMs < BATTERY_SAMPLE_MS) return;
  lastBatteryMs = now;
  if (BATTERY_DIVIDER_GAIN <= 0) return;
  batteryVolts = analogReadMilliVolts(SUPPLY_PIN) * 0.001f
    * BATTERY_DIVIDER_GAIN * BATTERY_CALIBRATION;
  batteryWarning = batteryVolts < BATTERY_WARNING_V;
  if (batteryVolts <= BATTERY_ABSOLUTE_MIN_V) {
    RequestStop(StopReason::LOW_BATTERY, true);
  } else if (batteryVolts < BATTERY_STOP_V) {
    if (!lowBatteryPending) {
      lowBatteryPending = true;
      lowBatterySinceMs = now;
    }
    if (now - lowBatterySinceMs >= BATTERY_LOW_HOLD_MS) {
      RequestStop(StopReason::LOW_BATTERY, true);
    }
  } else {
    lowBatteryPending = false;
  }
}

void LEDController() {
  const bool stopped = safetyLatched || systemState == SystemState::SAFETY_STOPPED;
  digitalWrite(LED_PIN, stopped ? ((millis() / 250) % 2) : batteryWarning);
}

bool OpenAcquisitionFile() {
  char path[20];
  bool available = false;
  for (uint32_t index = 1; index <= 999999; ++index) {
    snprintf(path, sizeof(path), "/P%06lu.BIN", static_cast<unsigned long>(index));
    if (!SD.exists(path)) { available = true; break; }
  }
  if (!available) return false;
  acquisitionFile = SD.open(path, FILE_WRITE);
  fileOpen = bool(acquisitionFile);
  if (!fileOpen) return false;
  const uint64_t anchor = NowUs();
  const uint64_t unixMs = utcSet ? utcAnchorMs + (anchor - utcAnchorUs) / 1000 : 0;
  const int length = snprintf(metadata, sizeof(metadata),
    "{\"format\":\"PHOTOCELLS\",\"version\":1,\"firmware\":\"1.0.0\","
    "\"boot_id\":%lu,\"acquisition_id\":%lu,\"file\":\"%s\","
    "\"timestamp_unit\":\"us\",\"timestamp_origin\":\"boot\","
    "\"anchor_us\":%llu,\"unix_ms\":%llu,\"utc_valid\":%s,"
    "\"duration_ms\":%lu,\"settling_ms\":%lu,\"motor_mV\":%lu,"
    "\"frame_bytes\":20,\"hole_numbering\":\"offline\",\"edges\":\"both\"}",
    static_cast<unsigned long>(bootId), static_cast<unsigned long>(acquisitionId), path,
    static_cast<unsigned long long>(anchor), static_cast<unsigned long long>(unixMs),
    utcSet ? "true" : "false", static_cast<unsigned long>(durationMs),
    static_cast<unsigned long>(settlingMs), static_cast<unsigned long>(motorMillivolts));
  if (length <= 0 || length >= int(sizeof(metadata))) return false;
  metadataCharacteristic.writeValue(metadata);
  if (!WriteSD(reinterpret_cast<const uint8_t*>(metadata), length)) return false;
  const uint8_t newline = '\n';
  if (!WriteSD(&newline, 1)) return false;
  acquisitionFile.flush();
  return !acquisitionFile.getWriteError();
}

void StartMeasurement() {
  uint8_t frame[FRAME_SIZE];
  // Capture can queue edges while BEGIN is written; BEGIN precedes them on SD.
  portENTER_CRITICAL(&captureMutex);
  measurementStartUs = NowUs();
  captureEnabled = true;
  portEXIT_CRITICAL(&captureMutex);
  BuildFrame(frame, 0x11, 0, measurementStartUs, 0);
  if (!WriteSD(frame, FRAME_SIZE)) return;
  TransmitFrame(frame);
  ChangeState(SystemState::MEASURING);
}

void PhotocellsSignalMeter() {
  for (size_t processed = 0; processed < 32; ++processed) {
    EdgeEvent event;
    portENTER_CRITICAL(&captureMutex);
    if (readIndex == writeIndex) {
      portEXIT_CRITICAL(&captureMutex);
      break;
    }
    event = eventBuffer[readIndex];
    readIndex = (readIndex + 1) % BUFFER_SIZE;
    portEXIT_CRITICAL(&captureMutex);
    uint8_t frame[FRAME_SIZE];
    BuildFrame(frame, 0x10, event.sequence, event.timestamp, event.level);
    WriteSD(frame, FRAME_SIZE);
    TransmitFrame(frame);
  }
}

void SDController() {
  if (fileOpen && sdHealthy && millis() - lastFlushMs >= SD_FLUSH_MS) {
    acquisitionFile.flush();
    lastFlushMs = millis();
    if (acquisitionFile.getWriteError()) {
      sdHealthy = false;
      RequestStop(StopReason::SD_FAILURE, true);
    }
  }
}

void BluetoothParser() {
  if (!bleReady || !commandCharacteristic.written()) return;

  uint8_t command[20] = {};

  if (commandCharacteristic.valueLength() != 20) { PublishStatus(3); return; }

  commandCharacteristic.readValue(command, sizeof(command));
  const uint8_t opcode = command[0];

  if (opcode == 3) { PublishStatus(); return; }

  if (opcode == 5) { RequestStop(StopReason::USER_SAFETY_STOP, true); PublishStatus(1); return; }

  if (opcode == 4 || opcode == 7) {
    if (systemState == SystemState::MEASURING || systemState == SystemState::SETTLING) {
      RequestStop(opcode == 4 ? StopReason::USER_STOP : StopReason::SESSION_ENDED, false);
    }
    PublishStatus(1);
    return;
  }

  if (opcode == 6) {
    if (systemState != SystemState::SAFETY_STOPPED) { PublishStatus(4); return; }

    SupplyController(true);

    if (buttonPressed || digitalRead(BUT_PIN) == LOW || BATTERY_DIVIDER_GAIN <= 0
        || !isfinite(batteryVolts) || batteryVolts < BATTERY_RECOVERY_V) {
      PublishStatus(5); return;
    }

    sdHealthy = SD.begin(CS_SD_PIN);

    if (!sdHealthy) { stopReason = StopReason::SD_FAILURE; PublishStatus(5); return; }

    safetyLatched = false;
    stopReason = StopReason::NONE;
    ChangeState(SystemState::READY);
    PublishStatus(1);
    return;
  }

  if (opcode == 2) {
    if (systemState != SystemState::READY) { PublishStatus(4); return; }

    utcAnchorMs = GetInteger(command + 1, 8);
    utcAnchorUs = NowUs();
    utcSet = utcAnchorMs > 0;
    PublishStatus(utcSet ? 1 : 5);
    return;
  }

  if (opcode != 1) { PublishStatus(3); return; }

  if (!dataCharacteristic.subscribed() || !statusCharacteristic.subscribed()) {
    PublishStatus(6); return;
  }

  const uint32_t requestedId = GetInteger(command + 1, 4);

  if (requestedId && requestedId == lastAcceptedId) { PublishStatus(2); return; }

  if (systemState != SystemState::READY) { PublishStatus(4); return; }

  const uint32_t requestedDuration = GetInteger(command + 5, 4);
  const uint32_t requestedSettling = GetInteger(command + 9, 4);

  if (!requestedId || requestedId <= lastAcceptedId || !requestedDuration
      || requestedDuration > MAX_ACQUISITION_MS || requestedSettling > MAX_ACQUISITION_MS) {
    PublishStatus(5); return;
  }
  
  SupplyController(true);

  if (systemState != SystemState::READY) { PublishStatus(4); return; }

  if (!isfinite(batteryVolts) || batteryVolts < BATTERY_RECOVERY_V
      || digitalRead(BUT_PIN) == LOW) { PublishStatus(5); return; }

  acquisitionId = requestedId;
  durationMs = requestedDuration;
  settlingMs = requestedSettling;
  motorMillivolts = GetInteger(command + 13, 4);

  portENTER_CRITICAL(&captureMutex);
  readIndex = writeIndex = 0;
  capturedEdges = lostEdges = 0;
  captureStopUs = 0;
  portEXIT_CRITICAL(&captureMutex);

  bleUnconfirmed = 0;
  stopReason = StopReason::NONE;

  if (!OpenAcquisitionFile()) {
    sdHealthy = false;
    RequestStop(StopReason::SD_FAILURE, true);
    return;
  }

  lastAcceptedId = requestedId;
  lastFlushMs = millis();

  ChangeState(SystemState::SETTLING);
  PublishStatus(1);

}

void StateMachineController() {
  if (systemState == SystemState::SETTLING && NowUs() - stateEnteredUs >= uint64_t(settlingMs) * 1000) {
    StartMeasurement();
  }

  if (systemState == SystemState::MEASURING) {
    if (lostEdges) RequestStop(StopReason::BUFFER_OVERFLOW, true);
    else if (NowUs() - measurementStartUs >= uint64_t(durationMs) * 1000) {
      RequestStop(StopReason::DURATION_ELAPSED, false);
    }
  }

  if (systemState != SystemState::STOPPING) return;

  portENTER_CRITICAL(&captureMutex);
  const bool empty = readIndex == writeIndex;
  portEXIT_CRITICAL(&captureMutex);

  if (!empty) return;

  if (fileOpen) {
    uint8_t frame[FRAME_SIZE];
    BuildFrame(frame, 0x12, capturedEdges, captureStopUs, static_cast<uint8_t>(stopReason));
    WriteSD(frame, FRAME_SIZE);
    TransmitFrame(frame);
    BuildFrame(frame, 0x13, lostEdges, bleUnconfirmed, sdHealthy ? 0 : 1);
    WriteSD(frame, FRAME_SIZE);
    TransmitFrame(frame);
    acquisitionFile.flush();
    if (acquisitionFile.getWriteError()) {
      sdHealthy = false;
      safetyLatched = true;
      stopReason = StopReason::SD_FAILURE;
    }
    acquisitionFile.close();
    fileOpen = false;
  }
  
  ChangeState(safetyLatched ? SystemState::SAFETY_STOPPED : SystemState::READY);
}

void setup() {
  Serial.begin(115200);
  pinMode(PHOTO_PIN, INPUT);
  pinMode(BUT_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(SUPPLY_PIN, INPUT);
  digitalWrite(LED_PIN, LOW);
  analogReadResolution(12);
  analogSetPinAttenuation(SUPPLY_PIN, ADC_11db);
  bootId = esp_random();
  SPI.begin();
  sdHealthy = SD.begin(CS_SD_PIN);
  bleReady = BLE.begin();
  if (bleReady) {
    BLE.setLocalName("J2050-Photocells");
    BLE.setAdvertisedService(acquisitionService);
    acquisitionService.addCharacteristic(commandCharacteristic);
    acquisitionService.addCharacteristic(statusCharacteristic);
    acquisitionService.addCharacteristic(dataCharacteristic);
    acquisitionService.addCharacteristic(metadataCharacteristic);
    BLE.addService(acquisitionService);
    metadataCharacteristic.writeValue(metadata);
    BLE.advertise();
  }
  attachInterrupt(digitalPinToInterrupt(PHOTO_PIN), PhotocellISR, CHANGE);
  SupplyController(true);
  if (!bleReady) RequestStop(StopReason::BLE_INITIALIZATION_FAILURE, true);
  else if (BATTERY_DIVIDER_GAIN <= 0) RequestStop(StopReason::CONFIGURATION_ERROR, true);
  else if (!sdHealthy) RequestStop(StopReason::SD_FAILURE, true);
  else if (systemState == SystemState::INITIALIZING) ChangeState(SystemState::READY);
  Serial.println("Photocell firmware started. State/reason are available over BLE.");
  if (BATTERY_DIVIDER_GAIN <= 0) Serial.println("Set BATTERY_DIVIDER_GAIN before acquisition.");
}

void loop() {
  ButtonController();
  SupplyController();
  if (bleReady) BLE.poll();
  BluetoothParser();
  StateMachineController();
  if (fileOpen) PhotocellsSignalMeter();
  SDController();
  StateMachineController();
  LEDController();
  if (millis() - lastStatusMs >= 1000) {
    PublishStatus();
    lastStatusMs = millis();
  }
}
