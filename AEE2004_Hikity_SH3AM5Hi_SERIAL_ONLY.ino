/*
  AEE2004 -> Hikity SH3AM5Hi
  Arduino Nano ATmega328P (5 V), MCP2515 8 MHz, 125 kbit/s.

  Vehicle CAN is LISTEN-ONLY. No CAN frames are transmitted.
  Steering commands are sent to the radio using the Junsun PSA (Rzc)
  CAN-box serial protocol, CAN type 127, 19200 baud, 8N1.

  Libraries:
    - autowp/arduino-mcp2515
    - SoftwareSerial (included with Arduino AVR core)

  IMPORTANT HARDWARE NOTES:
    1. Do not connect vehicle 12 V to Arduino pins.
    2. A1/A2/A3 are logic outputs for external automotive-rated drivers
       (relay modules or protected high-side driver inputs), NOT power outputs.
    3. Use a fused, automotive transient-protected 5 V supply for the Nano.
    4. Verify radio UART logic levels. Nano TX is 5 V. If radio RX is 3.3 V,
       use a divider/level shifter (e.g. 1 k series from Nano TX, 2 k from
       radio RX node to GND). Radio TX at 3.3 V is normally readable by a
       5 V ATmega328P, but verify its high level.
    5. Connect Nano GND, radio serial GND and CAN module GND together.
    6. This is prototype firmware. Test on a bench first.

  CAN signal mapping below follows the previously prepared AEE2004 mapping.
  Validate every mask against your exact AEE2004 signal workbook and live
  captures before connecting the vehicle outputs. The code deliberately
  turns outputs OFF when their source frames become stale.
*/

#include <SPI.h>
#include <mcp2515.h>
#include <SoftwareSerial.h>

// -----------------------------------------------------------------------------
// Hardware configuration
// -----------------------------------------------------------------------------

// MCP2515 module (8 MHz crystal)
static const uint8_t PIN_CAN_CS  = 10;
static const uint8_t PIN_CAN_INT = 2;  // polling is used; INT is reserved

// Junsun PSA serial connection.
// Nano D8 receives radio TX; Nano D9 transmits to radio RX.
static const uint8_t PIN_RADIO_RX = 8;
static const uint8_t PIN_RADIO_TX = 9;
static const uint32_t RADIO_BAUD = 19200;

SoftwareSerial radioSerial(PIN_RADIO_RX, PIN_RADIO_TX);
MCP2515 canController(PIN_CAN_CS);

// External automotive driver logic inputs. Active HIGH by default.
static const uint8_t PIN_ACC_DRIVER  = A1;
static const uint8_t PIN_BACK_DRIVER = A2;
static const uint8_t PIN_ILL_DRIVER  = A3;
static const uint8_t DRIVER_ACTIVE_LEVEL = HIGH;
static const uint8_t DRIVER_INACTIVE_LEVEL = LOW;

// -----------------------------------------------------------------------------
// CAN IDs, lengths and data byte locations
// -----------------------------------------------------------------------------

static const uint16_t CAN_ID_CDE_RADIO         = 0x21F; // 3 bytes
static const uint16_t CAN_ID_CMD_OPT           = 0x046; // 8 bytes
static const uint16_t CAN_ID_DONNEES_HABITACLE = 0x412; // 8 bytes

// CAN_125KBPS and MCP_8MHZ are intentional for this installation.
static const CAN_SPEED VEHICLE_CAN_SPEED = CAN_125KBPS;

// -----------------------------------------------------------------------------
// AEE2004 signal masks (verify against the exact vehicle configuration)
// -----------------------------------------------------------------------------

// 0x21F / CDE_RADIO, data[0]: steering-wheel buttons
static const uint8_t RADIO_SEEK_UP_MASK   = 0x80;
static const uint8_t RADIO_SEEK_DOWN_MASK = 0x40;
static const uint8_t RADIO_VOLUME_UP_MASK = 0x08;
static const uint8_t RADIO_VOLUME_DN_MASK = 0x04;
static const uint8_t RADIO_MODE_MASK      = 0x02;
static const uint8_t RADIO_LIST_MASK      = 0x01;
// data[1] is the signed rotary-wheel counter.

// 0x412 / DONNEES_HABITACLE, data[0]
static const uint8_t CABIN_APC_MASK     = 0x10; // +APC / ignition
static const uint8_t CABIN_REVERSE_MASK = 0x04; // manual gearbox reverse status

// 0x046 / CMD_OPT
// data[0] lighting states; data[4] reverse lamp command.
static const uint8_t CMD_FRONT_POSITION_MASK = 0xC0;
static const uint8_t CMD_DIPPED_BEAM_MASK    = 0x30;
static const uint8_t CMD_HIGH_BEAM_MASK      = 0x08;
static const uint8_t CMD_FRONT_FOG_MASK      = 0x06;
static const uint8_t CMD_REAR_POSITION_MASK  = 0xC0; // data[4]
static const uint8_t CMD_REAR_FOG_MASK       = 0x08; // data[4]
static const uint8_t CMD_REVERSE_LAMP_MASK   = 0x10; // data[4]

// -----------------------------------------------------------------------------
// Timing and behavior
// -----------------------------------------------------------------------------

static const uint32_t RADIO_FRAME_TIMEOUT_MS = 400;
static const uint32_t VEHICLE_FRAME_TIMEOUT_MS = 600;

// Each rotary encoder count becomes a separate NextTrack/PreviousTrack packet.
// A small spacing prevents a rapid burst from overwhelming the radio.
static const uint16_t WHEEL_COMMAND_GAP_MS = 100;
static const uint8_t WHEEL_QUEUE_SIZE = 32; // effective capacity 31
static const uint8_t MAX_WHEEL_STEPS_PER_FRAME = 16;

// Send one command packet on each newly detected button press.
// The PSA protocol sends serial command packets to the radio.
static const bool DEBUG_CAN_FRAMES = false;
static const bool DEBUG_RADIO_COMMANDS = true;

// -----------------------------------------------------------------------------
// Junsun PSA (Rzc) protocol button codes
// From JunsunPSACANRemote.h:
// Source=0x11, NextTrack=0x12, PreviousTrack=0x13,
// VolumeUp=0x14, VolumeDown=0x15, Mute=0x16.
// -----------------------------------------------------------------------------

enum RadioCommand : uint8_t {
  RADIO_SOURCE        = 0x11,
  RADIO_NEXT_TRACK    = 0x12,
  RADIO_PREVIOUS_TRACK= 0x13,
  RADIO_VOLUME_UP     = 0x14,
  RADIO_VOLUME_DOWN   = 0x15,
  RADIO_MUTE          = 0x16,
  RADIO_NEXT_ALBUM    = 0x17,
  RADIO_PREVIOUS_ALBUM= 0x18
};

enum PendingAction : int8_t {
  ACTION_NONE = -1,
  ACTION_NEXT_TRACK = 0,
  ACTION_PREVIOUS_TRACK = 1
};

struct CanFrameState {
  uint32_t lastMs;
  bool seen;
};

CanFrameState radioState = {0, false};
CanFrameState cmdState   = {0, false};
CanFrameState cabinState = {0, false};

uint8_t radioButtons = 0;
uint8_t cmdByte0 = 0;
uint8_t cmdByte4 = 0;
uint8_t cabinByte0 = 0;

int8_t previousWheelCounter = 0;
bool havePreviousWheelCounter = false;

// Queue for individual rotary wheel actions.
int8_t wheelQueue[WHEEL_QUEUE_SIZE];
uint8_t wheelHead = 0;
uint8_t wheelTail = 0;
uint32_t nextWheelSendAt = 0;

// Tracks currently asserted physical buttons to avoid retransmitting the
// same command on every 100 ms CAN status frame.
uint8_t previousButtonMask = 0;

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------

static bool isFresh(const CanFrameState &s, uint32_t timeoutMs) {
  return s.seen && (uint32_t)(millis() - s.lastMs) <= timeoutMs;
}

static void setDriver(uint8_t pin, bool on) {
  digitalWrite(pin, on ? DRIVER_ACTIVE_LEVEL : DRIVER_INACTIVE_LEVEL);
}

static void allVehicleOutputsOff() {
  setDriver(PIN_ACC_DRIVER, false);
  setDriver(PIN_BACK_DRIVER, false);
  setDriver(PIN_ILL_DRIVER, false);
}

static void printCanFrame(const struct can_frame &f) {
  Serial.print(F("CAN "));
  Serial.print(f.can_id, HEX);
  Serial.print(F(" ["));
  Serial.print(f.can_dlc);
  Serial.print(F("] "));
  for (uint8_t i = 0; i < f.can_dlc; ++i) {
    if (f.data[i] < 0x10) Serial.print('0');
    Serial.print(f.data[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

// Junsun PSA serial packet:
// FD | length | payload bytes... | checksum
// length includes its own byte, payload and checksum.
// checksum = sum(length + payload bytes), modulo 256.
static void sendPsaPayload(const uint8_t *payload, uint8_t payloadLength) {
  const uint8_t lengthByte = payloadLength + 2;
  uint8_t checksum = lengthByte;

  radioSerial.write((uint8_t)0xFD);
  radioSerial.write(lengthByte);

  for (uint8_t i = 0; i < payloadLength; ++i) {
    radioSerial.write(payload[i]);
    checksum = (uint8_t)(checksum + payload[i]);
  }

  radioSerial.write(checksum);

  if (DEBUG_RADIO_COMMANDS) {
    Serial.print(F("PSA TX: FD "));
    if (lengthByte < 0x10) Serial.print('0');
    Serial.print(lengthByte, HEX);
    Serial.print(' ');
    for (uint8_t i = 0; i < payloadLength; ++i) {
      if (payload[i] < 0x10) Serial.print('0');
      Serial.print(payload[i], HEX);
      Serial.print(' ');
    }
    if (checksum < 0x10) Serial.print('0');
    Serial.println(checksum, HEX);
  }
}

static void sendRadioCommand(uint8_t commandCode) {
  const uint8_t payload[2] = {0x02, commandCode};
  sendPsaPayload(payload, sizeof(payload));
}

// Add a single next/previous action to the ring queue.
static void queueWheelAction(int8_t action) {
  const uint8_t next = (uint8_t)((wheelHead + 1) % WHEEL_QUEUE_SIZE);
  if (next == wheelTail) {
    // Queue full. Drop new steps rather than blocking CAN reception.
    return;
  }
  wheelQueue[wheelHead] = action;
  wheelHead = next;
}

static void clearWheelQueue() {
  wheelHead = wheelTail;
}

// -----------------------------------------------------------------------------
// CAN frame decoders
// -----------------------------------------------------------------------------

static void processRadioFrame(const struct can_frame &f) {
  if (f.can_dlc != 3) return;

  radioButtons = f.data[0];
  radioState.lastMs = millis();
  radioState.seen = true;

  // Byte 1 is a signed counter. Signed subtraction handles 127 -> -128 wrap.
  const int8_t wheelNow = (int8_t)f.data[1];

  if (havePreviousWheelCounter) {
    const int8_t delta = (int8_t)(wheelNow - previousWheelCounter);
    if (delta != 0) {
      uint8_t steps = (delta > 0) ? (uint8_t)delta : (uint8_t)(-delta);
      if (steps > MAX_WHEEL_STEPS_PER_FRAME) {
        steps = MAX_WHEEL_STEPS_PER_FRAME;
      }

      // User's confirmed direction: clockwise = track/seek +.
      const int8_t action = (delta > 0) ? ACTION_NEXT_TRACK
                                        : ACTION_PREVIOUS_TRACK;
      while (steps--) queueWheelAction(action);
    }
  }

  previousWheelCounter = wheelNow;
  havePreviousWheelCounter = true;
}

static void processCmdOptFrame(const struct can_frame &f) {
  if (f.can_dlc != 8) return;
  cmdByte0 = f.data[0];
  cmdByte4 = f.data[4];
  cmdState.lastMs = millis();
  cmdState.seen = true;
}

static void processCabinFrame(const struct can_frame &f) {
  if (f.can_dlc != 8) return;
  cabinByte0 = f.data[0];
  cabinState.lastMs = millis();
  cabinState.seen = true;
}

static void receiveCanFrames() {
  struct can_frame f;

  // Drain all pending frames before doing slower serial/debug work.
  while (canController.readMessage(&f) == MCP2515::ERROR_OK) {
    // Ignore extended frames; these IDs are standard 11-bit identifiers.
    if (f.can_id & CAN_EFF_FLAG) continue;

    if (DEBUG_CAN_FRAMES) printCanFrame(f);

    switch (f.can_id) {
      case CAN_ID_CDE_RADIO:
        processRadioFrame(f);
        break;

      case CAN_ID_CMD_OPT:
        processCmdOptFrame(f);
        break;

      case CAN_ID_DONNEES_HABITACLE:
        processCabinFrame(f);
        break;

      default:
        break;
    }
  }
}

// -----------------------------------------------------------------------------
// Steering-wheel command translation
// -----------------------------------------------------------------------------

static uint8_t getCurrentButtonMask() {
  // Use only actual command bits; scan overflow flags 0x20 and 0x10 are ignored.
  return (uint8_t)(radioButtons &
      (RADIO_SEEK_UP_MASK | RADIO_SEEK_DOWN_MASK |
       RADIO_VOLUME_UP_MASK | RADIO_VOLUME_DN_MASK |
       RADIO_MODE_MASK | RADIO_LIST_MASK));
}

static void processSteeringButtons() {
  if (!isFresh(radioState, RADIO_FRAME_TIMEOUT_MS)) {
    previousButtonMask = 0;
    clearWheelQueue();
    return;
  }

  const uint8_t currentMask = getCurrentButtonMask();
  const uint8_t newlyPressed = (uint8_t)(currentMask & (uint8_t)~previousButtonMask);

  // Deterministic priority if multiple button bits are asserted simultaneously.
  if (newlyPressed & RADIO_VOLUME_UP_MASK) {
    sendRadioCommand(RADIO_VOLUME_UP);
  } else if (newlyPressed & RADIO_VOLUME_DN_MASK) {
    sendRadioCommand(RADIO_VOLUME_DOWN);
  } else if (newlyPressed & RADIO_SEEK_UP_MASK) {
    sendRadioCommand(RADIO_NEXT_TRACK);
  } else if (newlyPressed & RADIO_SEEK_DOWN_MASK) {
    sendRadioCommand(RADIO_PREVIOUS_TRACK);
  } else if (newlyPressed & RADIO_MODE_MASK) {
    sendRadioCommand(RADIO_SOURCE);
  } else if (newlyPressed & RADIO_LIST_MASK) {
    // The Junsun protocol has no dedicated "List" code. Map LIST to Source.
    // Change this mapping if your preferred behavior is different.
    sendRadioCommand(RADIO_SOURCE);
  }

  previousButtonMask = currentMask;
}

static void processWheelQueue() {
  if (!isFresh(radioState, RADIO_FRAME_TIMEOUT_MS)) {
    clearWheelQueue();
    return;
  }

  const uint32_t now = millis();
  if (wheelTail == wheelHead) return;
  if ((int32_t)(now - nextWheelSendAt) < 0) return;

  const int8_t action = wheelQueue[wheelTail];
  wheelTail = (uint8_t)((wheelTail + 1) % WHEEL_QUEUE_SIZE);

  if (action == ACTION_NEXT_TRACK) {
    sendRadioCommand(RADIO_NEXT_TRACK);
  } else if (action == ACTION_PREVIOUS_TRACK) {
    sendRadioCommand(RADIO_PREVIOUS_TRACK);
  }

  nextWheelSendAt = now + WHEEL_COMMAND_GAP_MS;
}

// -----------------------------------------------------------------------------
// ACC, reverse and illumination outputs
// -----------------------------------------------------------------------------

static void updateVehicleOutputs() {
  const bool cabinFresh = isFresh(cabinState, VEHICLE_FRAME_TIMEOUT_MS);
  const bool cmdFresh = isFresh(cmdState, VEHICLE_FRAME_TIMEOUT_MS);

  // ACC follows +APC directly. It turns OFF as soon as the fresh cabin
  // message reports ignition OFF, and also fails OFF if messages disappear.
  const bool ignitionOn =
      cabinFresh && ((cabinByte0 & CABIN_APC_MASK) != 0);

  // Reverse is accepted from either the cabin status or reverse-lamp command.
  const bool reverseFromCabin =
      cabinFresh && ((cabinByte0 & CABIN_REVERSE_MASK) != 0);
  const bool reverseFromCommand =
      cmdFresh && ((cmdByte4 & CMD_REVERSE_LAMP_MASK) != 0);
  const bool reverseOn = reverseFromCabin || reverseFromCommand;

  // Any exterior lighting turns illumination ON. Indicators, brake and
  // reverse are deliberately excluded.
  bool exteriorLightsOn = false;
  if (cmdFresh) {
    const bool frontPosition = (cmdByte0 & CMD_FRONT_POSITION_MASK) != 0;
    const bool dippedBeam = (cmdByte0 & CMD_DIPPED_BEAM_MASK) != 0;
    const bool highBeam = (cmdByte0 & CMD_HIGH_BEAM_MASK) != 0;
    const bool frontFog = (cmdByte0 & CMD_FRONT_FOG_MASK) != 0;
    const bool rearPosition = (cmdByte4 & CMD_REAR_POSITION_MASK) != 0;
    const bool rearFog = (cmdByte4 & CMD_REAR_FOG_MASK) != 0;

    exteriorLightsOn = frontPosition || dippedBeam || highBeam ||
                       frontFog || rearPosition || rearFog;
  }

  setDriver(PIN_ACC_DRIVER, ignitionOn);
  setDriver(PIN_BACK_DRIVER, reverseOn);
  setDriver(PIN_ILL_DRIVER, exteriorLightsOn);
}

// -----------------------------------------------------------------------------
// Setup and main loop
// -----------------------------------------------------------------------------

static void fatalCanError() {
  allVehicleOutputsOff();
  while (true) {
    delay(500);
  }
}

void setup() {
  // Set outputs LOW before initializing any peripherals.
  pinMode(PIN_ACC_DRIVER, OUTPUT);
  pinMode(PIN_BACK_DRIVER, OUTPUT);
  pinMode(PIN_ILL_DRIVER, OUTPUT);
  allVehicleOutputsOff();

  pinMode(PIN_CAN_INT, INPUT_PULLUP);

  Serial.begin(115200);
  radioSerial.begin(RADIO_BAUD);

  Serial.println(F("\nAEE2004 -> Hikity SH3AM5Hi"));
  Serial.println(F("PSA (Rzc) serial protocol, 19200 8N1"));
  Serial.println(F("MCP2515: 125 kbit/s, 8 MHz, listen-only"));

  SPI.begin();
  canController.reset();

  if (canController.setBitrate(VEHICLE_CAN_SPEED, MCP_8MHZ)
      != MCP2515::ERROR_OK) {
    Serial.println(F("ERROR: MCP2515 bitrate setup failed."));
    fatalCanError();
  }

  // This is intentionally passive: no CAN transmissions and no ACKs.
  if (canController.setListenOnlyMode() != MCP2515::ERROR_OK) {
    Serial.println(F("ERROR: could not set MCP2515 listen-only mode."));
    fatalCanError();
  }

  Serial.println(F("Ready. Waiting for CAN frames 0x21F, 0x046 and 0x412."));
}

void loop() {
  receiveCanFrames();

  // Steering commands are sent exclusively through the radio serial port.
  processSteeringButtons();
  processWheelQueue();

  // Independent hardwired vehicle outputs.
  updateVehicleOutputs();

  // No long delay: keep servicing the CAN receive buffer.
}
