// =============================================================
//  CONTROLLER NODE — ESP32
//  Distributed Electropneumatic Logic Reconstruction System
//
//  Responsibilities:
//    - Multiplexed continuity scanning (6x CD74HC4067)
//    - Topology graph reconstruction
//    - Relay-based limit switch contact emulation (4-ch relay)
//    - Pneumatic logic interpretation
//    - ESP-NOW wireless communication with Activator
//    - Heartbeat keepalive transmission
// =============================================================

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>

// -------------------------------------------------------------
//  SHARED SELECT PINS (connected to ALL 6 MUXes)
// -------------------------------------------------------------
#define MUX_S0  13
#define MUX_S1  12
#define MUX_S2  14
#define MUX_S3  27

// -------------------------------------------------------------
//  SENSING MULTIPLEXERS
//  All three share a single SIG input line.
// -------------------------------------------------------------
#define SENSE_SIG     16   // Common SIG pin for all sensing MUXes

#define SENSE_EN1     26   // Sensing MUX 1 Enable  (Groups: Relay1 & 2)
#define SENSE_EN2     25   // Sensing MUX 2 Enable  (Groups: Relay3 & 4)
#define SENSE_EN3     33   // Sensing MUX 3 Enable  (Groups: Relay5 & 6 + LS)

// -------------------------------------------------------------
//  INJECTION MULTIPLEXERS
//  All three share a single SIG output line.
// -------------------------------------------------------------
#define INJECT_SIG    4    // Common SIG pin for all injection MUXes

#define INJECT_EN1    32   // Injection MUX 1 Enable
#define INJECT_EN2    35   // Injection MUX 2 Enable  (INPUT_ONLY on ESP32!)
#define INJECT_EN3    34   // Injection MUX 3 Enable  (INPUT_ONLY on ESP32!)

// NOTE: GPIO34 and GPIO35 are INPUT-ONLY on ESP32.
//       Wire their MUX enable lines through a 74HC04 inverter
//       or NPN transistor driven from these pins, OR reassign
//       to output-capable GPIOs (e.g., GPIO17, GPIO18).
//       Flagged here for hardware revision.

// -------------------------------------------------------------
//  EMULATION RELAY MODULE (4-channel)
//  These relays recreate NO/NC contacts of remote limit switches
//  inside the reconstructed topology scan.
//  Active-LOW relay module assumed.
// -------------------------------------------------------------
#define RELAY_LS1_EMU   19   // Emulates Limit Switch 1 contact
#define RELAY_LS2_EMU   18   // Emulates Limit Switch 2 contact
#define RELAY_LS3_EMU   17   // Emulates Limit Switch 3 contact
#define RELAY_LS4_EMU   5    // Emulates Limit Switch 4 contact

// -------------------------------------------------------------
//  SYSTEM CONSTANTS
// -------------------------------------------------------------
#define NUM_MUX_CH        16   // Channels per MUX (CD74HC4067 = 16-ch)
#define TOTAL_TERMINALS   44   // 6 relays × 6 terminals + 4 LS terminals
// Relay terminals:  R1(A1,A2,NO1,NO2,NC1,NC2) × 6 = 36
// LS terminals:     LS1T1, LS1T2, LS2T1, LS2T2        =  4
// MUX3 C12–C15 =   4  (these 4 LS terminals)
// Total unique nodes scanned                          = 40 across 3 MUX groups

#define SCAN_STABLE_US    200  // microseconds — settle time after MUX select
#define HEARTBEAT_MS      2000 // heartbeat interval to activator

// -------------------------------------------------------------
//  ESP-NOW
// -------------------------------------------------------------
// Replace with your Activator ESP32's MAC address
uint8_t activatorMAC[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Packet structures
typedef struct {
  char  type[8];       // "CMD" or "BEAT"
  uint8_t relay[4];    // relay[0..3] = solenoid ON/OFF command
} TxPacket;

typedef struct {
  char    type[8];     // "FB"
  uint8_t ls[4];       // ls[0..3] = limit switch states from activator
} RxPacket;

TxPacket txPacket;
RxPacket rxPacket;
volatile bool newFeedback = false;

// -------------------------------------------------------------
//  TOPOLOGY GRAPH
//  adjacency[i][j] = true means terminal i and j are connected
// -------------------------------------------------------------
#define MAX_NODES 48
bool adjacency[MAX_NODES][MAX_NODES];

// Terminal index mapping (used for graph interpretation)
// MUX Group 1 — channels 0–11  → indices 0–11
// MUX Group 2 — channels 0–11  → indices 12–23
// MUX Group 3 — channels 0–15  → indices 24–39
// Emulation relay contacts      → indices 40–47 (virtual)

// Human-readable terminal names for debug
const char* termName[] = {
  "R1_A1","R1_A2","R1_NO1","R1_NO2","R1_NC1","R1_NC2",   // 0–5
  "R2_A1","R2_A2","R2_NO1","R2_NO2","R2_NC1","R2_NC2",   // 6–11
  "R3_A1","R3_A2","R3_NO1","R3_NO2","R3_NC1","R3_NC2",   // 12–17
  "R4_A1","R4_A2","R4_NO1","R4_NO2","R4_NC1","R4_NC2",   // 18–23
  "R5_A1","R5_A2","R5_NO1","R5_NO2","R5_NC1","R5_NC2",   // 24–29
  "R6_A1","R6_A2","R6_NO1","R6_NO2","R6_NC1","R6_NC2",   // 30–35
  "LS1_T1","LS1_T2","LS2_T1","LS2_T2"                    // 36–39
};
#define TERM_COUNT 40

// Relay coil terminal pairs [A1_index, A2_index]
const int relayCoils[6][2] = {
  {0,1},{6,7},{12,13},{18,19},{24,25},{30,31}
};

// Relay contact pairs [NO1,NO2, NC1,NC2]
const int relayContacts[6][4] = {
  {2,3,4,5},{8,9,10,11},{14,15,16,17},
  {20,21,22,23},{26,27,28,29},{32,33,34,35}
};

// -------------------------------------------------------------
//  LIMIT SWITCH STATE (received from activator)
// -------------------------------------------------------------
uint8_t lsState[4] = {0, 0, 0, 0};  // LS1–LS4

// -------------------------------------------------------------
//  SOLENOID COMMAND STATE
// -------------------------------------------------------------
uint8_t solenoidCmd[4] = {0, 0, 0, 0};

// -------------------------------------------------------------
//  TIMING
// -------------------------------------------------------------
unsigned long lastHeartbeat = 0;
unsigned long lastScan      = 0;
#define SCAN_INTERVAL_MS  100

// =============================================================
//  FUNCTION: setMuxChannel
//  Drives S0–S3 to select a specific MUX channel (0–15)
// =============================================================
void setMuxChannel(uint8_t ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  digitalWrite(MUX_S3, (ch >> 3) & 1);
  delayMicroseconds(SCAN_STABLE_US);
}

// =============================================================
//  FUNCTION: disableAllSensing / disableAllInjection
// =============================================================
void disableAllSensing() {
  digitalWrite(SENSE_EN1, HIGH);  // active-LOW enable (EN pin)
  digitalWrite(SENSE_EN2, HIGH);
  digitalWrite(SENSE_EN3, HIGH);
}

void disableAllInjection() {
  // For GPIO34/35 this is a no-op in firmware — handled by hardware
  // Treat these as active-LOW enables via transistor drivers
  digitalWrite(INJECT_EN1, HIGH);
  // INJECT_EN2 and INJECT_EN3 are input-only — controlled externally
  // TODO: reassign to output GPIOs in next hardware revision
}

// =============================================================
//  FUNCTION: injectSignal
//  Enable one injection MUX, select channel, assert 3.3V on SIG
// =============================================================
void injectSignal(uint8_t muxGroup, uint8_t channel) {
  disableAllInjection();
  setMuxChannel(channel);
  digitalWrite(INJECT_SIG, HIGH);   // inject 3.3V
  switch (muxGroup) {
    case 0: digitalWrite(INJECT_EN1, LOW);  break;
    // case 1/2: GPIO35/34 — hardware driver must be LOW
  }
  delayMicroseconds(SCAN_STABLE_US);
}

// =============================================================
//  FUNCTION: senseChannel
//  Returns true if SIG line reads HIGH on given MUX+channel
// =============================================================
bool senseChannel(uint8_t muxGroup, uint8_t channel) {
  disableAllSensing();
  setMuxChannel(channel);
  switch (muxGroup) {
    case 0: digitalWrite(SENSE_EN1, LOW); break;
    case 1: digitalWrite(SENSE_EN2, LOW); break;
    case 2: digitalWrite(SENSE_EN3, LOW); break;
  }
  delayMicroseconds(SCAN_STABLE_US);
  bool result = digitalRead(SENSE_SIG);
  return result;
}

// =============================================================
//  FUNCTION: runContinuityScan
//  Full O(n²) injection × sensing sweep.
//  Populates adjacency[][] matrix.
// =============================================================

// Maps flat terminal index → {muxGroup, channel}
struct MuxAddr { uint8_t group; uint8_t ch; };

MuxAddr termToMux(int idx) {
  if (idx < 12) return {0, (uint8_t)idx};         // MUX Group 1: C0–C11
  if (idx < 24) return {1, (uint8_t)(idx - 12)};  // MUX Group 2: C0–C11
  return           {2, (uint8_t)(idx - 24)};       // MUX Group 3: C0–C15
}

void runContinuityScan() {
  // Clear matrix
  memset(adjacency, 0, sizeof(adjacency));

  for (int inj = 0; inj < TERM_COUNT; inj++) {
    MuxAddr injAddr = termToMux(inj);
    injectSignal(injAddr.group, injAddr.ch);

    for (int sen = 0; sen < TERM_COUNT; sen++) {
      if (sen == inj) continue;
      MuxAddr senAddr = termToMux(sen);
      bool cont = senseChannel(senAddr.group, senAddr.ch);
      if (cont) {
        adjacency[inj][sen] = true;
        adjacency[sen][inj] = true;  // undirected
      }
    }

    // Release injection
    disableAllInjection();
    digitalWrite(INJECT_SIG, LOW);
  }

  disableAllSensing();
}

// =============================================================
//  FUNCTION: updateLimitSwitchEmulation
//  Energizes/de-energizes emulation relays based on LS states
//  received from activator. Active-LOW relay assumed.
// =============================================================
void updateLimitSwitchEmulation() {
  digitalWrite(RELAY_LS1_EMU, lsState[0] ? LOW : HIGH);
  digitalWrite(RELAY_LS2_EMU, lsState[1] ? LOW : HIGH);
  digitalWrite(RELAY_LS3_EMU, lsState[2] ? LOW : HIGH);
  digitalWrite(RELAY_LS4_EMU, lsState[3] ? LOW : HIGH);
}

// =============================================================
//  FUNCTION: interpretPneumaticLogic
//  Traverses reconstructed adjacency graph to determine
//  which solenoid outputs should be energized.
//
//  LOGIC RULES (customize per actual pneumatic schematic):
//    - A relay coil is considered energized if its A1 terminal
//      is connected (via graph) to a power rail node AND
//      A2 is connected to neutral.
//    - Relay coil energization closes NO contacts (NO1↔NO2)
//      and opens NC contacts.
//    - Power rail detection: A1 connected to node with no
//      upstream injection source → assumed live rail.
//
//  This is a simplified interpretation layer.
//  Extend with actual circuit schematic rules.
// =============================================================
void interpretPneumaticLogic() {
  // Determine which of the 6 virtual relays are energized
  // by checking if their coil terminals A1 & A2 form a
  // closed circuit in the graph (i.e., are in the same
  // connected component AND that component includes a
  // "live" terminal — meaning it received injection continuity
  // to a known power node).
  //
  // For this implementation: treat any A1–A2 adjacency as
  // "relay energized". Extend per real schematic.

  bool relayEnergized[6] = {false};

  for (int r = 0; r < 6; r++) {
    int a1 = relayCoils[r][0];
    int a2 = relayCoils[r][1];
    if (adjacency[a1][a2]) {
      relayEnergized[r] = true;
    }
  }

  // Map relay energization to solenoid commands
  // Solenoid 1 ← Relay 1 energized
  // Solenoid 2 ← Relay 2 energized
  // Solenoid 3 ← Relay 3 energized
  // Solenoid 4 ← Relay 4 energized
  // (Relay 5 & 6 reserved / extend as needed)
  for (int i = 0; i < 4; i++) {
    solenoidCmd[i] = relayEnergized[i] ? 1 : 0;
  }

  Serial.printf("[LOGIC] Sol: %d %d %d %d  |  Relays: %d%d%d%d%d%d\n",
    solenoidCmd[0], solenoidCmd[1], solenoidCmd[2], solenoidCmd[3],
    relayEnergized[0], relayEnergized[1], relayEnergized[2],
    relayEnergized[3], relayEnergized[4], relayEnergized[5]);
}

// =============================================================
//  FUNCTION: sendCommand
//  Transmits solenoid activation commands to activator via ESP-NOW
// =============================================================
void sendCommand() {
  memcpy(txPacket.type, "CMD", 4);
  for (int i = 0; i < 4; i++) txPacket.relay[i] = solenoidCmd[i];
  esp_now_send(activatorMAC, (uint8_t*)&txPacket, sizeof(txPacket));
}

// =============================================================
//  FUNCTION: sendHeartbeat
// =============================================================
void sendHeartbeat() {
  memcpy(txPacket.type, "BEAT", 5);
  memset(txPacket.relay, 0, sizeof(txPacket.relay));
  esp_now_send(activatorMAC, (uint8_t*)&txPacket, sizeof(txPacket));
}

// =============================================================
//  ESP-NOW CALLBACKS
// =============================================================
void onDataSent(const uint8_t* mac, esp_now_send_status_t status) {
  // Optional: log send status
}

void onDataRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (len == sizeof(RxPacket)) {
    memcpy(&rxPacket, data, sizeof(RxPacket));
    if (strncmp(rxPacket.type, "FB", 2) == 0) {
      for (int i = 0; i < 4; i++) lsState[i] = rxPacket.ls[i];
      newFeedback = true;
      Serial.printf("[RX] LS States: %d %d %d %d\n",
        lsState[0], lsState[1], lsState[2], lsState[3]);
    }
  }
}

// =============================================================
//  SETUP
// =============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== CONTROLLER NODE BOOT ===");

  // MUX select pins
  pinMode(MUX_S0, OUTPUT); digitalWrite(MUX_S0, LOW);
  pinMode(MUX_S1, OUTPUT); digitalWrite(MUX_S1, LOW);
  pinMode(MUX_S2, OUTPUT); digitalWrite(MUX_S2, LOW);
  pinMode(MUX_S3, OUTPUT); digitalWrite(MUX_S3, LOW);

  // Sensing MUX enable pins — default disabled (HIGH)
  pinMode(SENSE_EN1, OUTPUT); digitalWrite(SENSE_EN1, HIGH);
  pinMode(SENSE_EN2, OUTPUT); digitalWrite(SENSE_EN2, HIGH);
  pinMode(SENSE_EN3, OUTPUT); digitalWrite(SENSE_EN3, HIGH);

  // Sensing SIG — input with pull-down
  pinMode(SENSE_SIG, INPUT);

  // Injection SIG — output
  pinMode(INJECT_SIG, OUTPUT); digitalWrite(INJECT_SIG, LOW);

  // Injection MUX enables
  pinMode(INJECT_EN1, OUTPUT); digitalWrite(INJECT_EN1, HIGH);
  // GPIO34/35 are INPUT_ONLY — skip pinMode; hardware handles enable

  // Emulation relay outputs — default OFF (HIGH = relay off)
  pinMode(RELAY_LS1_EMU, OUTPUT); digitalWrite(RELAY_LS1_EMU, HIGH);
  pinMode(RELAY_LS2_EMU, OUTPUT); digitalWrite(RELAY_LS2_EMU, HIGH);
  pinMode(RELAY_LS3_EMU, OUTPUT); digitalWrite(RELAY_LS3_EMU, HIGH);
  pinMode(RELAY_LS4_EMU, OUTPUT); digitalWrite(RELAY_LS4_EMU, HIGH);

  // ESP-NOW init
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] ESP-NOW init failed");
    while (true) delay(1000);
  }
  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  // Register activator as peer
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, activatorMAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[ERR] Failed to add activator peer");
  }

  Serial.println("[OK] Controller ready.");
  Serial.printf("MAC: %s\n", WiFi.macAddress().c_str());
}

// =============================================================
//  LOOP
// =============================================================
void loop() {
  unsigned long now = millis();

  // --- Heartbeat ---
  if (now - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = now;
    sendHeartbeat();
    Serial.println("[BEAT] Heartbeat sent");
  }

  // --- Main Scan + Logic Cycle ---
  if (now - lastScan >= SCAN_INTERVAL_MS) {
    lastScan = now;

    // Phase 4: Update emulation relays with latest LS states
    if (newFeedback) {
      newFeedback = false;
      updateLimitSwitchEmulation();
    }

    // Phase 1: Full wiring topology scan
    runContinuityScan();

    // Phase 5: Interpret pneumatic logic from graph
    interpretPneumaticLogic();

    // Phase 6: Send solenoid commands to activator
    sendCommand();
  }
}
