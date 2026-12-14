/*
  Crossing Gates - OpenLCB node (Arduino Nano + MCP2515)

  Pin usage:
  - Pin 2   MCP2515 INT
  - Pin 10  MCP2515 CS
  - Pin 11  MOSI
  - Pin 12  MISO
  - Pin 13  SCK
  - Pin 3   Gate 1 servo
  - Pin 5   Gate 2 servo
  - Pin A0  Crossing signal 1, lamp A
  - Pin A1  Crossing signal 1, lamp B
  - Pin A2  Crossing signal 2, lamp A
  - Pin A3  Crossing signal 2, lamp B
  - Pin A5  Bell
  Note: A4/A5 are the I2C pins. A5 is used for the bell, so I2C is not available.

  Consumed events:
  - Set Closed: lights flash and bell rings, then after WARNING_MS the gates lower slowly
  - Set Open:   gates rise slowly, then lights and bell stop

  User settings (set from JMRI or another LCC configuration tool, stored in EEPROM):
  - Open and closed servo angle for each gate (0-180 degrees)
  - Bell mode: "Warning only" (bell stops when the gates are fully down) or
               "Continuous"   (bell rings until the gates start to rise)
  - Flash rate in flashes per minute per lamp (20-120, AREMA typical is 45-65)
  Changes take effect as soon as they are written. If the gates are at rest when an
  angle is changed, they move to the new angle right away so you can tune them live.

  Sequence:
    OPEN --close--> WARNING --timer--> LOWERING --done--> CLOSED
    CLOSED/LOWERING --open--> RAISING --done--> OPEN
    WARNING --open--> OPEN          (gates never moved)
    RAISING --close--> LOWERING     (another train arrives while gates are rising)
*/
//==============================================================

#include <Arduino.h>

// Debug output: define DEBUG before mdebugging.h so dP()/dPS() are active.
// Comment this out to remove all debug printing.
#define DEBUG Serial

// New ACan for MCP2515
#define ACAN_FREQ 8000000UL   // set for crystal freq feeding the MCP2515 chip
#define ACAN_CS_PIN 10        // set for the MCP2515 chip select pin, usually 10 on Nano
#define ACAN_INT_PIN 2        // set for the MCP2515 interrupt pin, usually 2 or 3
#define ACAN_RX_NBUF 2        // number of receive buffers
#define ACAN_TX_NBUF 2        // number of transmit buffers
#include <ACan/ACan.h>   // MCP2515 via ACAN2515, from OpenLCB_Single_Thread/src/ACan

// Board definitions
#define NUM_EVENT 2
#define MANU "WBRR"             // The manufacturer of node
#define MODEL "Crossing Gates"  // The model of the board
#define HWVERSION "0.1"         // Hardware version
#define SWVERSION "0.3"         // Software version

#include "Config.h"   // check RESET_TO_FACTORY_DEFAULTS here: if 1, EEPROM is wiped on every boot

#include <mdebugging.h>
#include "processCAN.h"           // Auto-select CAN library
#include "processor.h"            // auto-selects the processor type, EEPROM lib etc.
#include "OpenLCBHeader.h"        // System house-keeping.

#include <Servo.h>

// ===== Pin settings =====
#define PIN_SERVO_G1   3
#define PIN_SERVO_G2   5
#define PIN_S1_LAMP_A  A0
#define PIN_S1_LAMP_B  A1
#define PIN_S2_LAMP_A  A2
#define PIN_S2_LAMP_B  A3
#define PIN_BELL       A5

// Output polarity (these outputs are active-low; swap if your drivers are active-high)
#define LAMP_ON   LOW
#define LAMP_OFF  HIGH
#define BELL_ON   LOW
#define BELL_OFF  HIGH

// ===== Factory defaults for the user-configurable settings =====
// These are written to EEPROM on a factory reset, and are also used if EEPROM
// holds an out-of-range value (for example on a node upgraded from v0.2).
#define DEF_G1_OPEN_ANGLE     0
#define DEF_G1_CLOSED_ANGLE  45
#define DEF_G2_OPEN_ANGLE     0
#define DEF_G2_CLOSED_ANGLE  45
#define BELL_MODE_WARNING     0     // bell stops when gates reach bottom
#define BELL_MODE_CONTINUOUS  1     // bell rings until gates start to rise
#define DEF_BELL_MODE         BELL_MODE_WARNING
#define DEF_FLASH_FPM        60     // flashes per minute per lamp
#define MIN_FLASH_FPM        20
#define MAX_FLASH_FPM       120
#define MAX_ANGLE           180

// Timing (fixed)
#define WARNING_MS         500UL  // lights flash this long before gates start down
#define GATE_LOWER_MS     4000UL  // time for gates to travel fully down
#define GATE_RAISE_MS     3000UL  // time for gates to travel fully up
#define SERVO_SETTLE_MS    500UL  // keep servo pulses running this long after a move

// Behaviour options
#define DETACH_WHEN_IDLE      1   // 1 = stop servo pulses when gates are at rest (prevents jitter)

#define GATE_STEPS  100           // resolution of gate travel (0 = open, GATE_STEPS = closed)

// Event indices -- must match the order in eidtab[] below
#define EV_SET_CLOSED  0
#define EV_SET_OPEN    1

// CDI (Configuration Description Information) in xml, must match MemStruct
// See: http://openlcb.com/wp-content/uploads/2016/02/S-9.7.4.1-ConfigurationDescriptionInformation-2016-02-06.pdf
extern "C" {
    #define N(x) xN(x)     // allow the insertion of the value (x) ..
    #define xN(x) #x       // .. into the CDI string.
const char configDefInfo[] PROGMEM =
// ===== Enter User definitions below =====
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
        <min>0</min><max>)" N(MAX_ANGLE) R"(</max><default>)" N(DEF_G1_OPEN_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 1 Closed Angle</name>
        <min>0</min><max>)" N(MAX_ANGLE) R"(</max><default>)" N(DEF_G1_CLOSED_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 2 Open Angle</name>
        <min>0</min><max>)" N(MAX_ANGLE) R"(</max><default>)" N(DEF_G2_OPEN_ANGLE) R"(</default>
      </int>
      <int size='1'>
        <name>Gate 2 Closed Angle</name>
        <min>0</min><max>)" N(MAX_ANGLE) R"(</max><default>)" N(DEF_G2_CLOSED_ANGLE) R"(</default>
      </int>
    </group>
    <group>
      <name>Warning Devices</name>
      <int size='1'>
        <name>Bell Mode</name>
        <description>Warning only: bell stops when gates are down. Continuous: bell rings until gates rise.</description>
        <default>)" N(DEF_BELL_MODE) R"(</default>
        <map>
          <relation><property>0</property><value>Warning only</value></relation>
          <relation><property>1</property><value>Continuous</value></relation>
        </map>
      </int>
      <int size='2'>
        <name>Flash Rate</name>
        <description>Alternating flashes per minute per lamp ()" N(MIN_FLASH_FPM) R"(-)" N(MAX_FLASH_FPM) R"(, typical 45-65)</description>
        <min>)" N(MIN_FLASH_FPM) R"(</min><max>)" N(MAX_FLASH_FPM) R"(</max><default>)" N(DEF_FLASH_FPM) R"(</default>
      </int>
    </group>
  )" CDIfooter;
// ===== Enter User definitions above =====
} // end extern

// ===== MemStruct =====
//   Memory structure of EEPROM, must match CDI above
typedef struct {
  EVENT_SPACE_HEADER eventSpaceHeader; // MUST BE AT THE TOP OF STRUCT - DO NOT REMOVE!!!
  char nodeName[20];  // optional node-name, used by ACDI
  char nodeDesc[24];  // optional node-description, used by ACDI
  EventID setClosed;  // Consumed eventID which closes
  EventID setOpen;    // Consumed eventID which opens
  uint8_t g1OpenAngle;
  uint8_t g1ClosedAngle;
  uint8_t g2OpenAngle;
  uint8_t g2ClosedAngle;
  uint8_t bellMode;
  uint8_t flashRate[2]; // 16-bit value, big-endian as written by the config tool
} MemStruct; // EEPROM memory structure, must match the CDI above


extern "C" {
// ===== eventid Table =====
//  Array of the offsets to every eventID in MemStruct/EEPROM/mem, and P/C flags
//    -- each eventid needs to be identified as a consumer, a producer or both.
//    -- PEID = Producer-EID, CEID = Consumer, and PCEID = Producer/Consumer
//    -- note matching references to MemStruct.
//    -- order must match EV_SET_CLOSED / EV_SET_OPEN
const EIDTab eidtab[NUM_EVENT] PROGMEM = {CEID(setClosed), CEID(setOpen)};

// SNIP Short node description for use by the Simple Node Information Protocol
// See: http://openlcb.com/wp-content/uploads/2016/02/S-9.7.4.3-SimpleNodeInformation-2016-02-06.pdf
  extern const char SNII_const_data[] PROGMEM = "\001" MANU "\000" MODEL "\000" HWVERSION "\000" OlcbCommonVersion ; // last zero in double-quote

}; // end extern "C"

// PIP Protocol Identification Protocol uses a bit-field to indicate which protocols this node supports
// See 3.3.6 and 3.3.7 in http://openlcb.com/wp-content/uploads/2016/02/S-9.7.3-MessageNetwork-2016-02-06.pdf
uint8_t protocolIdentValue[6] = {
        pSimple | pDatagram | pMemConfig | pPCEvents | !pIdent    | pTeach     | !pStream   | !pReservation, // 1st byte
        pACDI   | pSNIP     | pCDI       | !pRemote  | !pDisplay  | !pTraction | !pFunction | !pDCC        , // 2nd byte
        0, 0, 0, 0                                                                                           // remaining 4 bytes
};

#define OLCB_NO_BLUE_GOLD  // blue/gold not used in this sketch

// ===== Application state =====
enum GateState   { GS_OPEN, GS_WARNING, GS_LOWERING, GS_CLOSED, GS_RAISING };
enum GateRequest { GR_NONE, GR_CLOSE, GR_OPEN };

Servo servo_g1;
Servo servo_g2;

GateState   gateState   = GS_OPEN;
GateRequest gateRequest = GR_NONE;   // set by pceCallback, handled in appProcess

int  gatePos = 0;                    // 0 = fully open, GATE_STEPS = fully closed
unsigned long stateStart     = 0;
unsigned long lastStep       = 0;
unsigned long lastFlash      = 0;
unsigned long servoIdleSince = 0;
bool flashing       = false;
bool flashPhase     = false;
bool servosAttached = false;

// ===== Working copies of the user settings (loaded from EEPROM) =====
uint8_t g1OpenAngle   = DEF_G1_OPEN_ANGLE;
uint8_t g1ClosedAngle = DEF_G1_CLOSED_ANGLE;
uint8_t g2OpenAngle   = DEF_G2_OPEN_ANGLE;
uint8_t g2ClosedAngle = DEF_G2_CLOSED_ANGLE;
uint8_t bellMode      = DEF_BELL_MODE;
unsigned long flashIntervalMs = 30000UL / DEF_FLASH_FPM;  // time between lamp toggles

// ===== Settings helpers =====
uint8_t readAngle(uint16_t addr, uint8_t def) {
  uint8_t v = NODECONFIG.read(addr);
  return (v <= MAX_ANGLE) ? v : def;
}

// Convert flashes per minute to the lamp toggle interval.
// One flash per lamp = one full A/B cycle = two toggles, so interval = 30000 / fpm.
// e.g. 60 fpm -> 500 ms, 45 fpm -> 667 ms
unsigned long fpmToInterval(uint16_t fpm) {
  return 30000UL / fpm;
}

// Read all user settings from EEPROM, replacing anything out of range with its default.
// Returns true if any gate angle changed.
bool loadSettings() {
  uint8_t o1 = g1OpenAngle, c1 = g1ClosedAngle, o2 = g2OpenAngle, c2 = g2ClosedAngle;

  g1OpenAngle   = readAngle(EEADDR(g1OpenAngle),   DEF_G1_OPEN_ANGLE);
  g1ClosedAngle = readAngle(EEADDR(g1ClosedAngle), DEF_G1_CLOSED_ANGLE);
  g2OpenAngle   = readAngle(EEADDR(g2OpenAngle),   DEF_G2_OPEN_ANGLE);
  g2ClosedAngle = readAngle(EEADDR(g2ClosedAngle), DEF_G2_CLOSED_ANGLE);

  bellMode = NODECONFIG.read(EEADDR(bellMode));
  if(bellMode > BELL_MODE_CONTINUOUS) bellMode = DEF_BELL_MODE;

  uint16_t fpm = ((uint16_t)NODECONFIG.read(EEADDR(flashRate)) << 8)
               |  (uint16_t)NODECONFIG.read(EEADDR(flashRate) + 1);
  if(fpm < MIN_FLASH_FPM || fpm > MAX_FLASH_FPM) fpm = DEF_FLASH_FPM;
  flashIntervalMs = fpmToInterval(fpm);

  dPS("\n G1 open/closed: ", (uint16_t)g1OpenAngle); dPS(" / ", (uint16_t)g1ClosedAngle);
  dPS("\n G2 open/closed: ", (uint16_t)g2OpenAngle); dPS(" / ", (uint16_t)g2ClosedAngle);
  dPS("\n Bell mode: ", (uint16_t)bellMode);
  dPS("\n Flash fpm: ", (uint16_t)fpm);

  return o1 != g1OpenAngle || c1 != g1ClosedAngle || o2 != g2OpenAngle || c2 != g2ClosedAngle;
}

// Write the factory defaults for the user settings into EEPROM
void writeDefaultSettings() {
  NODECONFIG.put(EEADDR(g1OpenAngle),   (uint8_t)DEF_G1_OPEN_ANGLE);
  NODECONFIG.put(EEADDR(g1ClosedAngle), (uint8_t)DEF_G1_CLOSED_ANGLE);
  NODECONFIG.put(EEADDR(g2OpenAngle),   (uint8_t)DEF_G2_OPEN_ANGLE);
  NODECONFIG.put(EEADDR(g2ClosedAngle), (uint8_t)DEF_G2_CLOSED_ANGLE);
  NODECONFIG.put(EEADDR(bellMode),      (uint8_t)DEF_BELL_MODE);
  NODECONFIG.put(EEADDR(flashRate),     (uint8_t)(DEF_FLASH_FPM >> 8));   // big-endian
  NODECONFIG.put(EEADDR(flashRate) + 1, (uint8_t)(DEF_FLASH_FPM & 0xFF));
}

// ===== Output helpers =====
void writeLamps(bool on, bool phase) {
  if(!on) {
    digitalWrite(PIN_S1_LAMP_A, LAMP_OFF);
    digitalWrite(PIN_S1_LAMP_B, LAMP_OFF);
    digitalWrite(PIN_S2_LAMP_A, LAMP_OFF);
    digitalWrite(PIN_S2_LAMP_B, LAMP_OFF);
    return;
  }
  digitalWrite(PIN_S1_LAMP_A, phase ? LAMP_OFF : LAMP_ON);
  digitalWrite(PIN_S1_LAMP_B, phase ? LAMP_ON  : LAMP_OFF);
  digitalWrite(PIN_S2_LAMP_A, phase ? LAMP_OFF : LAMP_ON);
  digitalWrite(PIN_S2_LAMP_B, phase ? LAMP_ON  : LAMP_OFF);
}

void startFlashing(unsigned long now) {
  if(flashing) return;
  flashing = true;
  flashPhase = false;
  lastFlash = now;
  writeLamps(true, flashPhase);
}

void stopFlashing() {
  flashing = false;
  writeLamps(false, false);
}

void setBell(bool on) {
  digitalWrite(PIN_BELL, on ? BELL_ON : BELL_OFF);
}

// Write the servo angles that correspond to the current gatePos
void applyGatePosition() {
  servo_g1.write(map(gatePos, 0, GATE_STEPS, g1OpenAngle, g1ClosedAngle));
  servo_g2.write(map(gatePos, 0, GATE_STEPS, g2OpenAngle, g2ClosedAngle));
}

void attachServos() {
  if(servosAttached) return;
  applyGatePosition();          // load the pulse width first so attach doesn't glitch to 90 degrees
  servo_g1.attach(PIN_SERVO_G1);
  servo_g2.attach(PIN_SERVO_G2);
  servosAttached = true;
}

void detachServos() {
  if(!servosAttached) return;
  servo_g1.detach();
  servo_g2.detach();
  servosAttached = false;
}

// Move gatePos one step toward target at the given interval.
// Returns true once the target has been reached.
bool stepGates(unsigned long now, int target, unsigned long interval) {
  if(gatePos == target) return true;
  if(now - lastStep >= interval) {
    lastStep = now;
    gatePos += (target > gatePos) ? 1 : -1;
    applyGatePosition();
  }
  return gatePos == target;
}

void enterState(GateState s, unsigned long now) {
  gateState  = s;
  stateStart = now;
  lastStep   = now;
}

void finishOpen(unsigned long now) {
  stopFlashing();
  setBell(false);
  servoIdleSince = now;
  enterState(GS_OPEN, now);
}

// ===== Process Consumer-eventIDs =====
// Called from Olcb_process() (not an interrupt), so it only records the request.
void pceCallback(uint16_t index) {
  dPS("\n pceCallback: ", (uint16_t)index);
  if(index == EV_SET_OPEN) {
    dP(" set Open");
    gateRequest = GR_OPEN;
  }
  else if(index == EV_SET_CLOSED) {
    dP(" set Closed");
    gateRequest = GR_CLOSE;
  }
}

// ===== Process inputs and Producers eventids =====
// USER defined
void produceFromInputs() {}  // no inputs, so ignore

/* Config tool:
 *  More: Reset/Reboot -- causes a reboot --> reads nid, and reads and sorts eids --> userInit();
 *  More: Update Complete -- no reboot --> reads and sorts eids --> userInit();
 *  Reset segment: Usr clear -- new set of new set of eids and blank strings (in system code), doesn't have to reboot --> userClear();
 *  Reset segment: Mfr clear -- original set of eids, blank strings --> userMfrClear().
 */

// userInitAll() -- include any initialization after Factory reset "Mfg clear" or "User clear"
//  -- clear or pre-define text variables and load default settings.
// USER defined
void userInitAll() {
    NODECONFIG.put(EEADDR(nodeName), ESTRING("CrossingGates"));
    NODECONFIG.put(EEADDR(nodeDesc), ESTRING("Gate Control"));
    writeDefaultSettings();
}

// userSoftReset() - include any initialization after a soft reset, ie after configuration changes.
// USER defined
void userSoftReset() {
  dP("\n In userSoftReset()"); Serial.flush();
  REBOOT;  // defined in processor.h for each mpu
}

// userHardReset() - include any initialization after a hard reset, ie on boot-up.
// USER defined
void userHardReset() {
  dP("\n In userHardReset()"); Serial.flush();
  REBOOT;  // defined in processor.h for each mpu
}

NodeID nodeid(NODE_ADDRESS);       // this node's nodeid, must be global and before OpenLCBMid.h
#include "OpenLCBMid.h"            // Essential, do not move or delete

// Callback from a Configuration write
// Reload the settings so changes take effect immediately. If the gates are at rest
// and an angle changed, move them to the new angle so it can be tuned live.
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func)
{
  dPS("\nuserConfigWritten: Addr: ", (uint32_t)address);
  dPS(" Len: ", (uint16_t)length);
  dPS(" Func: ", (uint8_t)func);

  bool anglesChanged = loadSettings();

  if(anglesChanged && (gateState == GS_OPEN || gateState == GS_CLOSED)) {
    attachServos();
    applyGatePosition();
    servoIdleSince = millis();       // detach again after SERVO_SETTLE_MS
  }

  // In warning-only mode the bell should not be ringing once the gates are down
  if(bellMode == BELL_MODE_WARNING && gateState == GS_CLOSED) setBell(false);
}

// Setup the io pins
// Outputs are written to OFF before being made outputs, so active-low lamps and bell
// don't blip on at power-up.
void setupIOPins() {
  digitalWrite(PIN_S1_LAMP_A, LAMP_OFF);
  digitalWrite(PIN_S1_LAMP_B, LAMP_OFF);
  digitalWrite(PIN_S2_LAMP_A, LAMP_OFF);
  digitalWrite(PIN_S2_LAMP_B, LAMP_OFF);
  digitalWrite(PIN_BELL, BELL_OFF);

  pinMode(PIN_S1_LAMP_A, OUTPUT);
  pinMode(PIN_S1_LAMP_B, OUTPUT);
  pinMode(PIN_S2_LAMP_A, OUTPUT);
  pinMode(PIN_S2_LAMP_B, OUTPUT);
  pinMode(PIN_BELL, OUTPUT);
}

// ===== Main application logic =====
void appProcess() {
  unsigned long now = millis();

  // --- Handle a pending event request ---
  if(gateRequest != GR_NONE) {
    GateRequest r = gateRequest;
    gateRequest = GR_NONE;

    if(r == GR_CLOSE) {
      switch(gateState) {
        case GS_OPEN:
          startFlashing(now);
          setBell(true);
          enterState(GS_WARNING, now);
          break;
        case GS_RAISING:            // another train while gates are rising: go back down
          setBell(true);
          attachServos();
          enterState(GS_LOWERING, now);
          break;
        default:                    // already warning, lowering or closed
          break;
      }
    }
    else { // GR_OPEN
      switch(gateState) {
        case GS_WARNING:            // gates never moved, just stop
          finishOpen(now);
          break;
        case GS_LOWERING:
        case GS_CLOSED:
          setBell(false);
          attachServos();
          enterState(GS_RAISING, now);
          break;
        default:                    // already open or raising
          break;
      }
    }
  }

  // --- Run the current state ---
  switch(gateState) {
    case GS_WARNING:
      if(now - stateStart >= WARNING_MS) {
        attachServos();
        enterState(GS_LOWERING, now);
      }
      break;

    case GS_LOWERING:
      if(stepGates(now, GATE_STEPS, GATE_LOWER_MS / GATE_STEPS)) {
        if(bellMode == BELL_MODE_WARNING) setBell(false);
        servoIdleSince = now;
        enterState(GS_CLOSED, now);
      }
      break;

    case GS_RAISING:
      if(stepGates(now, 0, GATE_RAISE_MS / GATE_STEPS)) {
        finishOpen(now);            // lights flash until gates are fully up
      }
      break;

    default:
      break;
  }

  // --- Flash the lamps ---
  if(flashing && now - lastFlash >= flashIntervalMs) {
    lastFlash += flashIntervalMs;   // keeps a steady rate even if loop() is briefly delayed
    if(now - lastFlash >= flashIntervalMs) lastFlash = now;  // resync after a long stall or rate change
    flashPhase = !flashPhase;
    writeLamps(true, flashPhase);
  }

  // --- Stop servo pulses when gates are at rest ---
  if(DETACH_WHEN_IDLE && servosAttached &&
     (gateState == GS_OPEN || gateState == GS_CLOSED) &&
     now - servoIdleSince >= SERVO_SETTLE_MS) {
    detachServos();
  }
}

// ==== Setup does initial configuration ======================
void setup() {
  #ifdef DEBUG
    Serial.begin(115200); while(!Serial);
    delay(500);
    dP("\n Crossing Gates");
  #endif

  setupIOPins();                     // outputs to a known OFF state as early as possible

  Olcb_init(nodeid, RESET_TO_FACTORY_DEFAULTS);

  loadSettings();                    // must come before the servos are first positioned

  // Start with gates open. The servos' real position is unknown at power-up,
  // so they move directly (not slowly) to the open position here.
  gatePos = 0;
  attachServos();
  servoIdleSince = millis();
  enterState(GS_OPEN, servoIdleSince);
}

// ==== Loop ==========================
void loop() {
  Olcb_process();
  appProcess();
}
