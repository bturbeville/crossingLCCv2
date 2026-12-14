/**
 * @file main.cpp
 * @brief Crossing Gates -- OpenLCB (LCC) node for an Arduino Nano + MCP2515.
 *
 * This file is the "glue" layer:
 *   - OpenLCB node description: CDI, EEPROM layout (MemStruct), event table,
 *     SNIP/PIP data and the library callbacks.
 *   - Loading / saving the user settings from / to EEPROM.
 *   - Driving the real pins and servos from the outputs of the
 *     hardware-independent crossing::Controller (lib/Crossing).
 *
 * Consumed events:
 *   - Set Closed: lamps flash and bell rings, then after the warning time the
 *                 gates lower slowly.
 *   - Set Open:   gates rise slowly, then lamps and bell stop.
 *
 * User settings (edited from JMRI or any LCC configuration tool, kept in
 * EEPROM, effective as soon as they are written): open/closed angle of each
 * gate, bell mode and flash rate. See README.md for details.
 *
 * Pin assignments are in Pins.h; node ID and factory reset are in Config.h.
 */
#include <Arduino.h>
#include <Servo.h>

#include "Pins.h"                 // also defines the ACAN_* settings used below
#include <ACan/ACan.h>            // MCP2515 via ACAN2515 (from OpenLCB_Single_Thread)

#include <Crossing.h>             // lib/Crossing: the gate/lamp/bell state machine

// ---- Node identity (SNIP) ----
#define NUM_EVENT  2
#define MANU       "WBRR"            // manufacturer
#define MODEL      "Crossing Gates"  // model
#define HWVERSION  "0.1"             // hardware version
#define SWVERSION  "0.4"             // software version

#include "Config.h"               // NODE_ADDRESS, RESET_TO_FACTORY_DEFAULTS

// Debug output is off in the release build. Build the "nano_debug"
// environment (or add -DDEBUG=Serial) to enable it. Note that every debug
// print blocks until the serial buffer drains.
#include <mdebugging.h>
#include "processCAN.h"           // auto-selects the CAN driver
#include "processor.h"            // auto-selects processor, EEPROM, REBOOT, etc.
#include "OpenLCBHeader.h"        // library house-keeping

// Event indices -- must match the order in eidtab[] and the CDI below.
#define EV_SET_CLOSED  0
#define EV_SET_OPEN    1

// =============================================================================
// CDI (Configuration Description Information) -- must match MemStruct.
// Spec: S-9.7.4.1 Configuration Description Information.
// The N() macro stringifies a numeric macro into the XML, so the min / max /
// default values shown in JMRI always match those enforced by the firmware.
// =============================================================================
extern "C" {
#define N(x) xN(x)
#define xN(x) #x
const char configDefInfo[] PROGMEM =
  CDIheader R"(
    <group>
      <name>Crossing Gates</name>
      <description>Gate Events</description>
      <eventid><name>Set Closed</name></eventid>
      <eventid><name>Set Open</name></eventid>
    </group>
    <group>
      <name>Gate Arms</name>
      <description>Servo angles in degrees (0-180)</description>
      <int size='1'>
        <name>Gate 1 Open Angle</name>
        <min>0</min><max>)" N(CROSSING_MAX_ANGLE) R"(</max><default>)" N(CROSSING_DEF_G1_OPEN_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 1 Closed Angle</name>
        <min>0</min><max>)" N(CROSSING_MAX_ANGLE) R"(</max><default>)" N(CROSSING_DEF_G1_CLOSED_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 2 Open Angle</name>
        <min>0</min><max>)" N(CROSSING_MAX_ANGLE) R"(</max><default>)" N(CROSSING_DEF_G2_OPEN_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 2 Closed Angle</name>
        <min>0</min><max>)" N(CROSSING_MAX_ANGLE) R"(</max><default>)" N(CROSSING_DEF_G2_CLOSED_ANGLE) R"(</default>
      </int>
    </group>
    <group>
      <name>Warning Devices</name>
      <int size='1'>
        <name>Bell Mode</name>
        <description>Warning only: bell stops when gates are down. Continuous: bell rings until gates rise.</description>
        <default>)" N(CROSSING_DEF_BELL_MODE) R"(</default>
        <map>
          <relation><property>0</property><value>Warning only</value></relation>
          <relation><property>1</property><value>Continuous</value></relation>
        </map>
      </int>
      <int size='2'>
        <name>Flash Rate</name>
        <description>Alternating flashes per minute per lamp ()" N(CROSSING_MIN_FLASH_FPM) R"(-)" N(CROSSING_MAX_FLASH_FPM) R"(, typical 45-65)</description>
        <min>)" N(CROSSING_MIN_FLASH_FPM) R"(</min><max>)" N(CROSSING_MAX_FLASH_FPM) R"(</max><default>)" N(CROSSING_DEF_FLASH_FPM) R"(</default>
      </int>
    </group>
  )" CDIfooter;
}  // extern "C"

// =============================================================================
// EEPROM layout -- must match the CDI above, field for field.
// Do not reorder or resize fields: existing nodes would read garbage.
// =============================================================================
typedef struct {
  EVENT_SPACE_HEADER eventSpaceHeader;  // MUST be first -- used by the library
  char    nodeName[20];                 // ACDI user name
  char    nodeDesc[24];                 // ACDI user description
  EventID setClosed;                    // consumed: close the crossing
  EventID setOpen;                      // consumed: open the crossing
  uint8_t g1OpenAngle;
  uint8_t g1ClosedAngle;
  uint8_t g2OpenAngle;
  uint8_t g2ClosedAngle;
  uint8_t bellMode;
  uint8_t flashRate[2];                 // 16-bit, big-endian as written by the config tool
} MemStruct;

extern "C" {
// Offsets of every event ID in MemStruct, flagged consumer/producer.
// Order must match EV_SET_CLOSED / EV_SET_OPEN.
const EIDTab eidtab[NUM_EVENT] PROGMEM = { CEID(setClosed), CEID(setOpen) };

// SNIP: Simple Node Information Protocol (S-9.7.4.3)
extern const char SNII_const_data[] PROGMEM =
    "\001" MANU "\000" MODEL "\000" HWVERSION "\000" OlcbCommonVersion;
}  // extern "C"

// PIP: Protocol Identification Protocol bit field (S-9.7.3, 3.3.6-3.3.7)
uint8_t protocolIdentValue[6] = {
  pSimple | pDatagram | pMemConfig | pPCEvents | !pIdent    | pTeach     | !pStream   | !pReservation,
  pACDI   | pSNIP     | pCDI       | !pRemote  | !pDisplay  | !pTraction | !pFunction | !pDCC,
  0, 0, 0, 0
};

#define OLCB_NO_BLUE_GOLD  // no blue/gold buttons on this board

// =============================================================================
// Application objects
// =============================================================================
static crossing::Controller crossingCtl;

static Servo         servos[crossing::kNumGates];
static const uint8_t servoPins[crossing::kNumGates] = { PIN_SERVO_G1, PIN_SERVO_G2 };

// What is currently on the hardware, so outputs are only written on change.
static struct {
  bool     lampsOn   = false;
  bool     lampPhase = false;
  bool     bell      = false;
  bool     servosAttached = false;
  uint16_t servoUs[crossing::kNumGates] = { 0, 0 };
} hw;

// =============================================================================
// Settings <-> EEPROM
// =============================================================================
static crossing::Settings readSettings() {
  crossing::Settings s;
  s.openAngle[0]   = NODECONFIG.read(EEADDR(g1OpenAngle));
  s.closedAngle[0] = NODECONFIG.read(EEADDR(g1ClosedAngle));
  s.openAngle[1]   = NODECONFIG.read(EEADDR(g2OpenAngle));
  s.closedAngle[1] = NODECONFIG.read(EEADDR(g2ClosedAngle));
  s.bellMode       = static_cast<crossing::BellMode>(NODECONFIG.read(EEADDR(bellMode)));
  s.flashFpm       = ((uint16_t)NODECONFIG.read(EEADDR(flashRate)) << 8)
                   |  (uint16_t)NODECONFIG.read(EEADDR(flashRate) + 1);
  s.sanitize();   // out-of-range values (e.g. blank EEPROM) -> defaults

  dPS("\n G1 open/closed: ", (uint16_t)s.openAngle[0]); dPS(" / ", (uint16_t)s.closedAngle[0]);
  dPS("\n G2 open/closed: ", (uint16_t)s.openAngle[1]); dPS(" / ", (uint16_t)s.closedAngle[1]);
  dPS("\n Bell mode: ", (uint16_t)s.bellMode);
  dPS("\n Flash fpm: ", (uint16_t)s.flashFpm);
  return s;
}

static void writeDefaultSettings() {
  const crossing::Settings d = crossing::Settings::defaults();
  NODECONFIG.put(EEADDR(g1OpenAngle),   d.openAngle[0]);
  NODECONFIG.put(EEADDR(g1ClosedAngle), d.closedAngle[0]);
  NODECONFIG.put(EEADDR(g2OpenAngle),   d.openAngle[1]);
  NODECONFIG.put(EEADDR(g2ClosedAngle), d.closedAngle[1]);
  NODECONFIG.put(EEADDR(bellMode),      (uint8_t)d.bellMode);
  NODECONFIG.put(EEADDR(flashRate),     (uint8_t)(d.flashFpm >> 8));    // big-endian
  NODECONFIG.put(EEADDR(flashRate) + 1, (uint8_t)(d.flashFpm & 0xFF));
}

// =============================================================================
// Hardware output layer
// =============================================================================
static void writeLamps(bool on, bool phase) {
  const uint8_t a = (on && !phase) ? LAMP_ON : LAMP_OFF;
  const uint8_t b = (on &&  phase) ? LAMP_ON : LAMP_OFF;
  digitalWrite(PIN_S1_LAMP_A, a);
  digitalWrite(PIN_S1_LAMP_B, b);
  digitalWrite(PIN_S2_LAMP_A, a);
  digitalWrite(PIN_S2_LAMP_B, b);
}

// Outputs are written OFF before being made outputs, so active-low lamps and
// the bell don't blip on at power-up.
static void setupIOPins() {
  writeLamps(false, false);
  digitalWrite(PIN_BELL, BELL_OFF);
  pinMode(PIN_S1_LAMP_A, OUTPUT);
  pinMode(PIN_S1_LAMP_B, OUTPUT);
  pinMode(PIN_S2_LAMP_A, OUTPUT);
  pinMode(PIN_S2_LAMP_B, OUTPUT);
  pinMode(PIN_BELL, OUTPUT);
}

// Copy the controller's desired outputs onto the hardware, touching only
// what changed.
static void driveOutputs() {
  const bool lampsOn = crossingCtl.lampsOn();
  const bool phase   = crossingCtl.lampPhase();
  if (lampsOn != hw.lampsOn || (lampsOn && phase != hw.lampPhase)) {
    writeLamps(lampsOn, phase);
    hw.lampsOn = lampsOn;
    hw.lampPhase = phase;
  }

  const bool bell = crossingCtl.bellOn();
  if (bell != hw.bell) {
    digitalWrite(PIN_BELL, bell ? BELL_ON : BELL_OFF);
    hw.bell = bell;
  }

  if (crossingCtl.servosActive()) {
    for (uint8_t g = 0; g < crossing::kNumGates; g++) {
      const uint16_t us = crossingCtl.servoMicros(g);
      // Set the pulse before attach() so the servo doesn't glitch to 90 degrees.
      if (!hw.servosAttached || us != hw.servoUs[g]) {
        servos[g].writeMicroseconds(us);
        hw.servoUs[g] = us;
      }
      if (!hw.servosAttached) servos[g].attach(servoPins[g]);
    }
    hw.servosAttached = true;
  } else if (hw.servosAttached) {
    // Stop pulsing at rest: no jitter or hum, and no load on the supply.
    for (uint8_t g = 0; g < crossing::kNumGates; g++) servos[g].detach();
    hw.servosAttached = false;
  }
}

// =============================================================================
// OpenLCB callbacks
// =============================================================================

// Consumed event received. Called from Olcb_process() (not an interrupt).
void pceCallback(uint16_t index) {
  dPS("\n pceCallback: ", (uint16_t)index);
  if (index == EV_SET_CLOSED)    crossingCtl.requestClose();
  else if (index == EV_SET_OPEN) crossingCtl.requestOpen();
}

// No inputs, so nothing is produced.
void produceFromInputs() {}

/* Config tool actions:
 *  More > Reset/Reboot     -> reboot; reads node ID, reads and sorts event IDs
 *  More > Update Complete  -> no reboot; reads and sorts event IDs
 *  Reset > User clear      -> new event IDs, blank strings     -> userInitAll()
 *  Reset > Mfr clear       -> original event IDs, blank strings -> userInitAll()
 */
void userInitAll() {
  NODECONFIG.put(EEADDR(nodeName), ESTRING("CrossingGates"));
  NODECONFIG.put(EEADDR(nodeDesc), ESTRING("Gate Control"));
  writeDefaultSettings();
}

void userSoftReset() {
  dP("\n In userSoftReset()");
  REBOOT;  // defined per-MCU in processor.h
}

void userHardReset() {
  dP("\n In userHardReset()");
  REBOOT;
}

NodeID nodeid(NODE_ADDRESS);   // must be global and before OpenLCBMid.h
#include "OpenLCBMid.h"        // essential -- do not move or delete

// A configuration tool wrote to memory: reload settings so changes take
// effect immediately (gates at rest move straight to a changed angle).
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func) {
  dPS("\nuserConfigWritten: Addr: ", (uint32_t)address);
  dPS(" Len: ", (uint16_t)length);
  dPS(" Func: ", (uint8_t)func);
  crossingCtl.applySettings(readSettings(), millis());
  driveOutputs();
}

// =============================================================================
// Arduino entry points
// =============================================================================
void setup() {
#ifdef DEBUG
  Serial.begin(115200);
  delay(500);
  dP("\n Crossing Gates");
#endif

  setupIOPins();                               // known OFF state as early as possible
  Olcb_init(nodeid, RESET_TO_FACTORY_DEFAULTS);

  // Start open. The servos' real position is unknown at power-up, so they
  // move directly (not slowly) to the open position.
  crossingCtl.begin(readSettings(), millis());
  driveOutputs();
}

void loop() {
  Olcb_process();
  crossingCtl.update(millis());
  driveOutputs();
}
