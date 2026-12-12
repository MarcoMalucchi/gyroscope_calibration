/*
  PHOTOCELL ACQUISITION FIRMWARE
  Board: Arduino Nano ESP32. Communication/file protocol: version 2.

  PURPOSE AND OPERATION
  Record timestamps of rising and falling photocell edges to characterise
  the phonic wheel. The motor is controlled manually by the operator.
  The ISR queues raw edges; loop() writes the same binary records to SD
  and submits them over BLE. Hole/revolution identification is done offline.

  Configure BATTERY_DIVIDER_GAIN = (Rtop + Rbottom) / Rbottom for the installed
  voltage divider before acquisition. Zero causes a configuration stop.
  The stop button is active LOW. The LED is assumed active HIGH.
  Battery thresholds and timing constants below remain configurable.

  STATES AND STOPPING
  Power-up -> INITIALIZING -> READY if initialisation checks pass.
  START -> SETTLING -> MEASURING -> STOPPING -> READY on normal completion.
  Safety requests disable capture, then drain pending events and attempt
  finalisation before entering latched SAFETY_STOPPED.
  CLEAR_STOP returns to READY only after recovery checks pass.
  BLE disconnection continues SD acquisition. END_SESSION returns to READY;
  BLE stays available. A firmware stop leaves motor shutdown to the operator.

  BLE ENDPOINTS
  Service UUID: 8d317100-8b5c-4c70-9a5c-335a8fc00000.
  Characteristic UUIDs share that prefix, with the final four digits below:
    0001 commands  - write text commands WITH RESPONSE.
    0002 status    - read/subscribe to short text, e.g. READY, MEASURING,
                     STOPPING, SAFETY_STOPPED, ACCEPTED or ERR_STATE.
    0003 data      - subscribe to the measurement byte stream.
    0004 metadata  - read the complete acquisition JSON header (GATT long read).
    0005 details   - read a JSON status snapshot with state/reason names,
                     counters, battery voltage and the latest reply.
  Subscribe to status AND data before START. Read metadata after START is
  accepted. GET_STATUS refreshes status/details; use it after reconnecting.
  Status values are snapshots and can be replaced by subsequent updates.

  COMMAND FORMAT
  Commands are case-sensitive ASCII/UTF-8 text terminated by a newline (LF).
  A command may span BLE writes of at most 20 bytes. Acknowledge each write
  before sending the next one. Max assembled text length is 127 bytes,
  excluding the LF. Integer arguments contain decimal digits only.
  Examples below omit the final LF visually; it must still be transmitted.

    START <acquisition_id> <duration_ms> <settling_ms> <motor_mV>
      acquisition_id: positive integer identifying one recording, 1..4294967295.
                      IDs increase within a boot. Repeating the last accepted
                      ID returns DUPLICATE_START and does not apply new settings.
      duration_ms:    recording duration, 1..86400000 ms (24 hours).
                      Timing starts when capture is enabled after settling.
                      Arduino enforces this duration locally.
      settling_ms:    delay before recording, 0..86400000 ms. Zero skips the wait.
                      Capture is disabled during settling; monitoring continues.
      motor_mV:       operator-entered motor voltage in millivolts, 0..4294967295.
                      Metadata only; it does not command or measure motor voltage.
                      The parser does not enforce the motor's physical ratings.
      All four arguments are required. START is accepted in READY, subject to
      subscription, battery and button checks, then prepares a new SD file.
      Example: START 1 54000 10000 6000
               acquisition 1, record 54 s after 10 s settling, entered voltage 6 V.
      Typical notifications: SETTLING, ACCEPTED, then MEASURING. Completion
      produces STOPPING, ending records/footer, and READY.

    SET_TIME <unix_ms> - supply positive Unix time in milliseconds while READY.
                        Optional calendar-time anchor; edge timing uses the
                        monotonic Arduino clock. Example: SET_TIME 1796990400000
    GET_STATUS        - publish the current state and refresh detailed status.
    STOP_ACQUISITION  - end the active recording normally and return to READY.
    SAFETY_STOP       - request a latched safety stop.
    CLEAR_STOP        - attempt recovery from SAFETY_STOPPED.
    END_SESSION       - finish an active recording normally, or acknowledge
                        the request if already idle. Remain available in READY.
  No-argument commands must be sent without additional arguments.
  ACCEPTED acknowledges a request; the final state reports stop completion.

  DATA AND SD FORMAT
  SD file: one JSON header line + binary frames + one JSON footer line.
  Filenames are allocated as /P000001.BIN, /P000002.BIN, etc., without
  intentionally reusing an existing filename.
  The data characteristic transmits the binary frames and footer; retrieve
  the header separately from the metadata characteristic.

  Frame layout (27 bytes; multi-byte integers are little endian):
    bytes  0..7   ASCII type, zero-padded: EDGE, BEGIN, END or SUMMARY.
    bytes  8..11  uint32 sequence; SUMMARY uses this for lost-edge count.
    bytes 12..19  uint64 boot-relative timestamp in microseconds;
                  SUMMARY uses this field for the BLE-unsent counter.
    byte  20      pin level for EDGE: 1 = rising, 0 = falling. Otherwise zero.
    bytes 21..24  uint32 acquisition ID.
    bytes 25..26  CRC16-CCITT over bytes 0..24, initial 0xffff, polynomial 0x1021.
  BEGIN has sequence zero. EDGE sequence starts at one. END carries the
  detected-edge count, including an unstored event if overflow occurred.
  A complete acquisition ends with END, SUMMARY, then the JSON footer.
  After SUMMARY, read the newline-terminated footer before the next frame.

  The footer contains stop_reason, sd_healthy and ble_unconfirmed.
  ble_unconfirmed counts outgoing frames/byte sequences that could not be
  fully submitted to BLE. It is not a count of lost optical edges or a
  receiver acknowledgement. The footer samples it before transmitting
  itself, so a failed footer transmission appears only in later status.
  SUMMARY samples the counter earlier, before its own transmission.
  The footer is constructed before the final flush; a later flush error
  is reflected in final status and may not be reflected in the saved footer.

  BLE writes/notifications carry at most 20 bytes here, so one frame spans
  two notifications. Reassemble the stream, check CRCs and sequence numbers.
  There is no automatic replay; import the complete SD file after BLE gaps.
  A missing footer indicates incomplete finalisation. Periodic flushing
  limits pending data, but cannot guarantee recovery after abrupt power loss.
*/

#include <ArduinoBLE.h>
#include <SPI.h>
#include <SD.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <math.h>
#include <errno.h>
#include <stdlib.h>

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
constexpr size_t FRAME_SIZE = 27;

enum class SystemState : uint8_t {
  INITIALIZING,
  READY,
  SETTLING,
  MEASURING,
  STOPPING,
  SAFETY_STOPPED
};
enum class StopReason : uint8_t {
  NONE,
  DURATION_ELAPSED,
  USER_STOP,
  SESSION_ENDED,
  BUTTON_PRESSED,
  LOW_BATTERY,
  SD_FAILURE,
  BUFFER_OVERFLOW,
  USER_SAFETY_STOP,
  CONFIGURATION_ERROR,
  BLE_INITIALIZATION_FAILURE
};

struct EdgeEvent {
  uint64_t timestamp;
  uint32_t sequence;
  uint8_t level;
};

SystemState systemState = SystemState::INITIALIZING;
StopReason stopReason = StopReason::NONE;
BLEService acquisitionService("8d317100-8b5c-4c70-9a5c-335a8fc00000");
BLECharacteristic commandCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00001", BLEWrite, 20);
BLECharacteristic statusCharacteristic(
    "8d317100-8b5c-4c70-9a5c-335a8fc00002", BLERead | BLENotify, 20);
BLECharacteristic dataCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00003", BLENotify, 20);
BLECharacteristic metadataCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00004", BLERead, 512);
BLECharacteristic detailsCharacteristic("8d317100-8b5c-4c70-9a5c-335a8fc00005", BLERead, 512);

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

uint64_t NowUs() {
  return static_cast<uint64_t>(esp_timer_get_time());
}

void PutInteger(uint8_t* output, uint64_t value, size_t count) {
  for (size_t i = 0; i < count; ++i)
    output[i] = (value >> (8 * i)) & 0xff;
}

uint16_t FrameCRC(const uint8_t* input) {
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < FRAME_SIZE - 2; ++i) {
    crc ^= uint16_t(input[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
  }
  return crc;
}

void BuildFrame(
    uint8_t* frame, const char* type, uint32_t sequence, uint64_t timestamp, uint8_t value) {
  memset(frame, 0, FRAME_SIZE);
  memcpy(frame, type, strlen(type));
  PutInteger(frame + 8, sequence, 4);
  PutInteger(frame + 12, timestamp, 8);
  frame[20] = value;
  PutInteger(frame + 21, acquisitionId, 4);
  PutInteger(frame + 25, FrameCRC(frame), 2);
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

const char* StateName(SystemState state) {
  switch (state) {
    case SystemState::INITIALIZING:
      return "INITIALIZING";
    case SystemState::READY:
      return "READY";
    case SystemState::SETTLING:
      return "SETTLING";
    case SystemState::MEASURING:
      return "MEASURING";
    case SystemState::STOPPING:
      return "STOPPING";
    case SystemState::SAFETY_STOPPED:
      return "SAFETY_STOPPED";
  }
  return "UNKNOWN";
}

const char* StopReasonName(StopReason reason) {
  switch (reason) {
    case StopReason::NONE:
      return "NONE";
    case StopReason::DURATION_ELAPSED:
      return "DURATION_ELAPSED";
    case StopReason::USER_STOP:
      return "USER_STOP";
    case StopReason::SESSION_ENDED:
      return "SESSION_ENDED";
    case StopReason::BUTTON_PRESSED:
      return "BUTTON_PRESSED";
    case StopReason::LOW_BATTERY:
      return "LOW_BATTERY";
    case StopReason::SD_FAILURE:
      return "SD_FAILURE";
    case StopReason::BUFFER_OVERFLOW:
      return "BUFFER_OVERFLOW";
    case StopReason::USER_SAFETY_STOP:
      return "USER_SAFETY_STOP";
    case StopReason::CONFIGURATION_ERROR:
      return "CONFIGURATION_ERROR";
    case StopReason::BLE_INITIALIZATION_FAILURE:
      return "BLE_INITIALIZATION_FAILURE";
  }
  return "UNKNOWN";
}

void PublishStatus(const char* reply = "") {

  uint32_t detected, lost;
  portENTER_CRITICAL(&captureMutex);
  detected = capturedEdges;
  lost = lostEdges;
  portEXIT_CRITICAL(&captureMutex);

  char battery[24] = "null";

  if (isfinite(batteryVolts))
    snprintf(battery, sizeof(battery), "%.3f", batteryVolts);

  char details[512];

  snprintf(details,
      sizeof(details),
      "{\"version\":2,\"state\":\"%s\",\"stop_reason\":\"%s\","
      "\"reply\":\"%s\",\"acquisition_id\":%lu,\"detected_edges\":%lu,"
      "\"lost_edges\":%lu,\"ble_unsent\":%lu,\"battery_V\":%s,"
      "\"sd_healthy\":%s,\"battery_warning\":%s}",
      StateName(systemState),
      StopReasonName(stopReason),
      reply,
      static_cast<unsigned long>(acquisitionId),
      static_cast<unsigned long>(detected),
      static_cast<unsigned long>(lost),
      static_cast<unsigned long>(bleUnconfirmed),
      battery,
      sdHealthy ? "true" : "false",
      batteryWarning ? "true" : "false");
  if (bleReady) {
    detailsCharacteristic.writeValue(details);
    statusCharacteristic.writeValue(reply[0] ? reply : StateName(systemState));
  }
}

void ChangeState(SystemState nextState) {
  systemState = nextState;
  stateEnteredUs = NowUs();
  PublishStatus();
}

void RequestStop(StopReason reason, bool safety) {
  safetyLatched = safetyLatched || safety;
  if (systemState == SystemState::SAFETY_STOPPED)
    return;
  if (systemState == SystemState::STOPPING) {
    if (safety
        && (stopReason == StopReason::DURATION_ELAPSED || stopReason == StopReason::USER_STOP
            || stopReason == StopReason::SESSION_ENDED)) {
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
  if (!fileOpen || !sdHealthy)
    return false;
  if (acquisitionFile.write(bytes, count) != count || acquisitionFile.getWriteError()) {
    sdHealthy = false;
    RequestStop(StopReason::SD_FAILURE, true);
    return false;
  }
  return true;
}

void TransmitBytes(const uint8_t* bytes, size_t count) {
  if (!bleReady || !BLE.connected() || !dataCharacteristic.subscribed()) {
    ++bleUnconfirmed;
    return;
  }
  for (size_t offset = 0; offset < count; offset += 20) {
    const size_t chunk = count - offset < 20 ? count - offset : 20;
    if (!dataCharacteristic.writeValue(bytes + offset, chunk)) {
      ++bleUnconfirmed;
      return;
    }
  }
}

void TransmitFrame(const uint8_t* frame) {
  TransmitBytes(frame, FRAME_SIZE);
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
    if (now - buttonHighSinceMs >= BUTTON_RELEASE_MS)
      buttonPressed = false;
  }
}

void SupplyController(bool force = false) {
  const uint32_t now = millis();
  if (!force && now - lastBatteryMs < BATTERY_SAMPLE_MS)
    return;

  lastBatteryMs = now;

  if (BATTERY_DIVIDER_GAIN <= 0)
    return;

  batteryVolts =
      analogReadMilliVolts(SUPPLY_PIN) * 0.001f * BATTERY_DIVIDER_GAIN * BATTERY_CALIBRATION;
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
    if (!SD.exists(path)) {
      available = true;
      break;
    }
  }
  if (!available)
    return false;
  acquisitionFile = SD.open(path, FILE_WRITE);
  fileOpen = bool(acquisitionFile);
  if (!fileOpen)
    return false;
  const uint64_t anchor = NowUs();
  const uint64_t unixMs = utcSet ? utcAnchorMs + (anchor - utcAnchorUs) / 1000 : 0;
  const int length = snprintf(metadata,
      sizeof(metadata),
      "{\"format\":\"PHOTOCELLS\",\"version\":2,\"firmware\":\"1.1.0\","
      "\"boot_id\":%lu,\"acquisition_id\":%lu,\"file\":\"%s\","
      "\"timestamp_unit\":\"us\",\"timestamp_origin\":\"boot\","
      "\"anchor_us\":%llu,\"unix_ms\":%llu,\"utc_valid\":%s,"
      "\"duration_ms\":%lu,\"settling_ms\":%lu,\"motor_mV\":%lu,"
      "\"frame_bytes\":27,\"hole_numbering\":\"offline\",\"edges\":\"both\"}",
      static_cast<unsigned long>(bootId),
      static_cast<unsigned long>(acquisitionId),
      path,
      static_cast<unsigned long long>(anchor),
      static_cast<unsigned long long>(unixMs),
      utcSet ? "true" : "false",
      static_cast<unsigned long>(durationMs),
      static_cast<unsigned long>(settlingMs),
      static_cast<unsigned long>(motorMillivolts));
  if (length <= 0 || length >= int(sizeof(metadata)))
    return false;
  metadataCharacteristic.writeValue(metadata);
  if (!WriteSD(reinterpret_cast<const uint8_t*>(metadata), length))
    return false;
  const uint8_t newline = '\n';
  if (!WriteSD(&newline, 1))
    return false;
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
  BuildFrame(frame, "BEGIN", 0, measurementStartUs, 0);
  if (!WriteSD(frame, FRAME_SIZE))
    return;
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
    BuildFrame(frame, "EDGE", event.sequence, event.timestamp, event.level);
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

bool ParseUnsigned(const char* token, uint64_t maximum, uint64_t& value) {
  if (!token || !token[0])
    return false;
  for (const char* character = token; *character; ++character) {
    if (*character < '0' || *character > '9')
      return false;
  }
  errno = 0;
  char* end;
  value = strtoull(token, &end, 10);
  return errno != ERANGE && *end == '\0' && value <= maximum;
}

void HandleCommand(char* message) {
  char* context = nullptr;
  char* name = strtok_r(message, " \t\r", &context);
  if (!name) {
    PublishStatus("ERR_COMMAND");
    return;
  }
  char* arguments[5] = {};
  size_t argumentCount = 0;
  char* token;
  while ((token = strtok_r(nullptr, " \t\r", &context))) {
    if (argumentCount == 5) {
      PublishStatus("ERR_ARGUMENT");
      return;
    }
    arguments[argumentCount++] = token;
  }
  if (strcmp(name, "START") != 0 && strcmp(name, "SET_TIME") != 0 && argumentCount) {
    PublishStatus("ERR_ARGUMENT");
    return;
  }
  if (strcmp(name, "GET_STATUS") == 0) {
    PublishStatus();
    return;
  }
  if (strcmp(name, "SAFETY_STOP") == 0) {
    RequestStop(StopReason::USER_SAFETY_STOP, true);
    PublishStatus("ACCEPTED");
    return;
  }
  if (strcmp(name, "STOP_ACQUISITION") == 0 || strcmp(name, "END_SESSION") == 0) {
    if (systemState == SystemState::MEASURING || systemState == SystemState::SETTLING) {
      const StopReason reason =
          strcmp(name, "STOP_ACQUISITION") == 0 ? StopReason::USER_STOP : StopReason::SESSION_ENDED;
      RequestStop(reason, false);
    }
    PublishStatus("ACCEPTED");
    return;
  }
  if (strcmp(name, "CLEAR_STOP") == 0) {
    if (systemState != SystemState::SAFETY_STOPPED) {
      PublishStatus("ERR_STATE");
      return;
    }
    SupplyController(true);
    if (buttonPressed || digitalRead(BUT_PIN) == LOW || BATTERY_DIVIDER_GAIN <= 0
        || !isfinite(batteryVolts) || batteryVolts < BATTERY_RECOVERY_V) {
      PublishStatus("ERR_CONDITION");
      return;
    }
    sdHealthy = SD.begin(CS_SD_PIN);
    if (!sdHealthy) {
      stopReason = StopReason::SD_FAILURE;
      PublishStatus("ERR_SD");
      return;
    }
    safetyLatched = false;
    stopReason = StopReason::NONE;
    ChangeState(SystemState::READY);
    PublishStatus("ACCEPTED");
    return;
  }
  if (strcmp(name, "SET_TIME") == 0) {
    if (systemState != SystemState::READY) {
      PublishStatus("ERR_STATE");
      return;
    }
    uint64_t suppliedTime;
    if (argumentCount != 1 || !ParseUnsigned(arguments[0], UINT64_MAX, suppliedTime)
        || !suppliedTime || suppliedTime > UINT64_MAX - MAX_ACQUISITION_MS) {
      PublishStatus("ERR_ARGUMENT");
      return;
    }
    utcAnchorMs = suppliedTime;
    utcAnchorUs = NowUs();
    utcSet = true;
    PublishStatus("ACCEPTED");
    return;
  }
  if (strcmp(name, "START") != 0) {
    PublishStatus("ERR_COMMAND");
    return;
  }
  uint64_t values[4];
  if (argumentCount != 4) {
    PublishStatus("ERR_ARGUMENT");
    return;
  }
  for (size_t i = 0; i < 4; ++i) {
    if (!ParseUnsigned(arguments[i], UINT32_MAX, values[i])) {
      PublishStatus("ERR_ARGUMENT");
      return;
    }
  }
  const uint32_t requestedId = values[0];
  const uint32_t requestedDuration = values[1];
  const uint32_t requestedSettling = values[2];
  if (!requestedId || !requestedDuration || requestedDuration > MAX_ACQUISITION_MS
      || requestedSettling > MAX_ACQUISITION_MS) {
    PublishStatus("ERR_ARGUMENT");
    return;
  }
  if (requestedId == lastAcceptedId) {
    PublishStatus("DUPLICATE_START");
    return;
  }
  if (systemState != SystemState::READY) {
    PublishStatus("ERR_STATE");
    return;
  }
  if (requestedId < lastAcceptedId) {
    PublishStatus("ERR_ACQUISITION_ID");
    return;
  }
  if (!dataCharacteristic.subscribed() || !statusCharacteristic.subscribed()) {
    PublishStatus("ERR_SUBSCRIBE");
    return;
  }
  SupplyController(true);
  if (systemState != SystemState::READY) {
    PublishStatus("ERR_STATE");
    return;
  }
  if (!isfinite(batteryVolts) || batteryVolts < BATTERY_RECOVERY_V || buttonPressed
      || digitalRead(BUT_PIN) == LOW) {
    PublishStatus("ERR_CONDITION");
    return;
  }
  acquisitionId = requestedId;
  durationMs = requestedDuration;
  settlingMs = requestedSettling;
  motorMillivolts = values[3];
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
  PublishStatus("ACCEPTED");
}

void BluetoothParser() {
  static char message[128];
  static size_t length = 0;
  static bool discarding = false;
  if (!bleReady || !BLE.connected()) {
    length = 0;
    discarding = false;
    return;
  }
  if (!commandCharacteristic.written())
    return;
  uint8_t chunk[20];
  const int count = commandCharacteristic.readValue(chunk, sizeof(chunk));
  for (int i = 0; i < count; ++i) {
    const char character = static_cast<char>(chunk[i]);
    if (character == '\n') {
      if (!discarding) {
        message[length] = '\0';
        HandleCommand(message);
      }
      length = 0;
      discarding = false;
    } else if (!discarding) {
      if (character == '\0' || length == sizeof(message) - 1) {
        discarding = true;
        length = 0;
        PublishStatus("ERR_COMMAND_LENGTH");
      } else {
        message[length++] = character;
      }
    }
  }
}

void FinishStopping() {
  // Capture is disabled. Wait until the main loop has drained pending events.
  portENTER_CRITICAL(&captureMutex);
  const bool bufferEmpty = readIndex == writeIndex;
  portEXIT_CRITICAL(&captureMutex);
  if (!bufferEmpty)
    return;

  if (fileOpen) {
    uint8_t frame[FRAME_SIZE];
    BuildFrame(frame, "END", capturedEdges, captureStopUs, 0);
    WriteSD(frame, FRAME_SIZE);
    TransmitFrame(frame);
    BuildFrame(frame, "SUMMARY", lostEdges, bleUnconfirmed, 0);
    WriteSD(frame, FRAME_SIZE);
    TransmitFrame(frame);
    char footer[160];
    const int size = snprintf(footer,
        sizeof(footer),
        "{\"stop_reason\":\"%s\",\"sd_healthy\":%s,\"ble_unconfirmed\":%lu}\n",
        StopReasonName(stopReason),
        sdHealthy ? "true" : "false",
        static_cast<unsigned long>(bleUnconfirmed));
    WriteSD(reinterpret_cast<const uint8_t*>(footer), size);
    TransmitBytes(reinterpret_cast<const uint8_t*>(footer), size);
    acquisitionFile.flush();
    if (acquisitionFile.getWriteError()) {
      sdHealthy = false;
      safetyLatched = true;
      stopReason = StopReason::SD_FAILURE;
    }
    acquisitionFile.close();
    fileOpen = false;
  }

  if (safetyLatched) {
    ChangeState(SystemState::SAFETY_STOPPED);
  } else {
    ChangeState(SystemState::READY);
  }
}

void StateMachineController() {
  switch (systemState) {
    case SystemState::INITIALIZING:
      // Initialisation is performed by setup().
      break;

    case SystemState::READY:
      // Wait for START. Commands and safety monitors run in loop().
      break;

    case SystemState::SETTLING:
      if (NowUs() - stateEnteredUs >= uint64_t(settlingMs) * 1000) {
        StartMeasurement();
      }
      break;

    case SystemState::MEASURING:
      if (lostEdges) {
        RequestStop(StopReason::BUFFER_OVERFLOW, true);
      } else if (NowUs() - measurementStartUs >= uint64_t(durationMs) * 1000) {
        RequestStop(StopReason::DURATION_ELAPSED, false);
      }
      break;

    case SystemState::STOPPING:
      FinishStopping();
      break;

    case SystemState::SAFETY_STOPPED:
      // Remain latched until CLEAR_STOP passes the recovery checks.
      break;
  }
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
    acquisitionService.addCharacteristic(detailsCharacteristic);
    BLE.addService(acquisitionService);
    metadataCharacteristic.writeValue(metadata);
    BLE.advertise();
  }

  attachInterrupt(digitalPinToInterrupt(PHOTO_PIN), PhotocellISR, CHANGE);
  SupplyController(true);

  if (!bleReady)
    RequestStop(StopReason::BLE_INITIALIZATION_FAILURE, true);
  else if (BATTERY_DIVIDER_GAIN <= 0)
    RequestStop(StopReason::CONFIGURATION_ERROR, true);
  else if (!sdHealthy)
    RequestStop(StopReason::SD_FAILURE, true);
  else if (systemState == SystemState::INITIALIZING)
    ChangeState(SystemState::READY);
  Serial.println("Photocell firmware started. State/reason are available over BLE.");
  if (BATTERY_DIVIDER_GAIN <= 0)
    Serial.println("Set BATTERY_DIVIDER_GAIN before acquisition.");
}

void loop() {
  ButtonController();
  SupplyController();
  if (bleReady)
    BLE.poll();
  BluetoothParser();
  StateMachineController();
  if (fileOpen)
    PhotocellsSignalMeter();
  SDController();
  StateMachineController();
  LEDController();
  if (millis() - lastStatusMs >= 1000) {
    PublishStatus();
    lastStatusMs = millis();
  }
}
