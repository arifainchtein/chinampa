#include "Arduino.h"
#include <DeviceSerial.h>  // the serial number is the efuse MAC (2026-10-30)
#include <LittleFS.h>
#include <NewPing.h>
#include <ChinampaWifiManager.h>
#include <Timer.h>
#include <PCF8563TimeManager.h>
#include <Esp32SecretManager.h>
#include <FastLED.h>
#include <TM1637Display.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DataManager.h>
#include <ChinampaData.h>
#include <DigitalStablesData.h>
#include <sha1.h>
#include <totp.h>
#include <LoRa.h>
#include <ErrorDefinitions.h>
#include <ErrorManager.h>
#include <Wire.h>
#include <VitalSignsTracker.h>
#include <SolarPowerData.h>       // WeatherForecastUpdate / WeatherForecast8Update - Annabelle's packets, measured not decoded
#include <DeviceCommandRecord.h>  // Paula's / Annabelle's signal-survey ping
#include <LinkAckRecord.h>        // the answer to that ping
#include <LinkHealthRecord.h>     // link diagnosis, see the "LoRa Link-Health Diagnosis" doc
#include <LinkHealthTracker.h>
#include <esp_arduino_version.h>
#include <Preferences.h>          // the system pause survives a reboot (2026-11-23)
#include "WebPage.h"              // the web page, gzipped (build_web.py from web/index.html, 2026-12-01)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <esp_core_dump.h>  // crash capture needs the IDF 5 core-dump API (core 3.x); chinampa builds on core 2.0.17 too
#endif

#define UI_CLK 23
#define UI1_DAT 26
#define UI2_DAT 25
#define LED_PIN 19
#define NUM_LEDS 8
#define OP_MODE 34
#define RTC_BATT_VOLT 36
#define FISH_TANK_OUTFLOW_FLOW_METER 39
#define TANK_LEVEL_TRIGGER 5
#define TANK_LEVEL_ECHO 35
#define TANK_LEVEL_MAX_DISTANCE 60                                                              // in cm
NewPing fish_tank_height_sensor(TANK_LEVEL_TRIGGER, TANK_LEVEL_ECHO, TANK_LEVEL_MAX_DISTANCE);  // NewPing setup of pins and maximum distance.
#define LED_PIN 19
#define PUMP_RELAY_PIN 32
#define FISH_OUTPUT_SOLENOID_RELAY 18
#define RTC_CLK_OUT 4
#define SCK 14
#define MOSI 13
#define MISO 12
#define LoRa_SS 15
#define LORA_RESET 16
#define LORA_DI0 17

//bool turningPumpOn = false;
//bool turningPumpOff = false;

uint8_t displayStatus = 0;
uint8_t loraLastResult = -99;
LoRaError cadResult;

ErrorManager errorManager;
float avgRssi = 0;
#define REG_OP_MODE 0x01
#define REG_IRQ_FLAGS 0x12
#define REG_RSSI_VALUE 0x1B
#define MODE_CAD 0x87
#define IRQ_CAD_DONE_MASK 0x04
#define IRQ_CAD_DETECTED_MASK 0x02

#define CAD_TIMEOUT 5000    // CAD timeout in milliseconds
#define MAX_RETRIES 5       // Maximum transmission retries
#define MIN_BACKOFF 500     // Minimum backoff time in milliseconds
#define MAX_BACKOFF 1500    // Maximum backoff time in milliseconds
#define RSSI_THRESHOLD -85  // RSSI threshold in dBm

int badPacketCount = 0;
byte msgCount = 0;         // count of outgoing messages
byte localAddress = 0xFF;  // address of this device
byte destination = 0xAA;
bool initiatedWifi = false;
const float R1 = 1000000.0;  // Resistance of R1 in ohms (1 MΩ)
const float R2 = 2000000.0;  // Resistance of R2 in ohms (2 MΩ)
const float Vref = 3.3;
bool cleareddisplay1 = false;
int delayTime = 10;
bool loraActive = false;
bool opmode = false;
String serialNumber;
uint8_t secondsSinceLastDataSampling = 0;
PCF8563TimeManager timeManager(Serial);
GeneralFunctions generalFunctions;
Esp32SecretManager secretManager(timeManager);

// Vital signs - wall powered and never sleeps, so only the reset, uptime (awakeSecondsTotal),
// TX duration and TX-failure parts apply. Sent after the data pulse every
// VITAL_SIGNS_INTERVAL_MS, and right after every boot. See VitalSignsTracker.h and
// Projects/Annabelle/VitalSigns_Design.pdf.
VitalSignsTracker vitalSigns;
const uint32_t FIRMWARE_BUILD = VitalSignsTracker::buildStamp(__DATE__, __TIME__);
// Firmware version (2026-11-23), like Paula and Annabelle: answered to GetFirmware and printed at boot. It is the
// release number ProjectWallLabelMaker cuts (GitHub release / tag), so add 1 with every flashed release; the build
// time (and FIRMWARE_BUILD in the Vital Signs record Annabelle stores) tells two builds of one version apart.
// 4 = 2026-11-13: core 2.0.17 baseline, confirmed stable in the greenhouse.
// 5 = 2026-11-23 08:21: spill protection - system pause (alerts 11/12/13, ClearPause/TestPause at the serial
//     port) and sump ceiling (10), -99 = no reading, odd sump records rejected, SetFishQFactor/GetFishQFactor,
//     GetFirmware. Its drain cap counted all circulation time: a false pause 12 at 11:26.
// 6 = 2026-11-23 afternoon: over LoRa from Annabelle's page or Paula: ClearPause (DEVICE_COMMAND_CLEAR_PAUSE) and
//     a test alert (DEVICE_COMMAND_TEST_ALERT: code 14 for 5 min, pump untouched; also TestAlert at the serial
//     port); the drain cap (12) counts only over-full draining; learned limits; GetSerialNumber,
//     GetProductDefinition and SetProductDefinition as Daffodil (PaulaDeployer's upgrade no longer ends in an error).
// 7 = 2026-12-01: a web page on the Sump's WiFi (http://<Chinampa's IP>/, Daffodil-style: settings, power,
//     diagnostics, sensor pills) with a Clear pause button - a stuck pause no longer needs Paula or the serial port.
// 8 = 2026-12-01: the page shows the 8 status LEDs as the board does, each with what its colour means; restartWifi()
//     no longer writes leds[9]-[13] (past the end of the 8-LED array).
//     2026-12-02: fish sensor plausibility (alerts 16/17, see "Fish sensor plausibility") - a fish reading that
//     says the tank got fuller while the pump was off is not believed (condensation on the ultrasonic sensor).
// 9 = 2026-12-02: alerts 6-9 send a record when they start and end, not every 5 s (Chinampa was deaf to FISHTANK's
//     LoRa a quarter of the time in them - fish data went stale).
// 11 = 2026-12-14: fish rule C - pump off, an over-full reading >= 2 x followMinCm() fuller than the emptiest reading
//     believed since the pump went quiet is not believed (12 Dec 17:43 / 18:49 stuck 11.3 cm, 8 Dec 04:10).
const int firmwareVersion = 11;
#define FIRMWARE_BUILD_TIME __DATE__ " " __TIME__
#define VITAL_SIGNS_GAP_MS 1000                          // after the data packet, so Annabelle has read it
#define VITAL_SIGNS_INTERVAL_MS (10UL * 60UL * 1000UL)
unsigned long lastVitalSignsMs = 0;

// Event log (LittleFS, survives resets and power loss): boots with their reset reason, crashes
// (from the core dump), WiFi drops with the ESP32's disconnect reason, reconnects, and Sump pull
// failures. Read it with the serial command GetEventLog.
//
// Why: chinampa pulls the Sump data over the Sump's own WiFi (SSID SumpTrough, 192.168.4.1).
// Nothing used to reconnect after a drop, and if the Sump was unreachable at boot setApMode()
// switched to access-point mode for good - both leave LED 4 green/red (no WiFi data) until a
// manual reset. checkWifi() now retries.
#define EVENT_LOG_FILE "/eventlog.txt"
#define EVENT_LOG_OLD_FILE "/eventlog.old"
#define EVENT_LOG_MAX_BYTES 16384        // then the log moves to EVENT_LOG_OLD_FILE and starts again
#define LAST_CRASH_FILE "/lastcrash.txt" // newest crash summary line + its fingerprint
#define WIFI_RETRY_SECONDS 120           // no Sump WiFi this long -> start a new connection attempt
#define SUMP_PULL_FAIL_LOG 3             // log when this many WiFi pulls in a row fail
bool fsMounted = false;
String lastCrash = "";
volatile bool wifiDisconnectEvent = false;  // set by the WiFi event task, handled in checkWifi()
volatile uint8_t wifiLastDisconnectReason = 0;
bool wifiWasConnected = false;
uint32_t wifiDownSeconds = 0;               // consecutive seconds without the Sump WiFi
uint16_t wifiDropCount = 0;                 // since boot
uint16_t wifiReconnectCount = 0;            // since boot
bool wifiDroppedSinceVitals = false;
uint16_t sumpPullFailStreak = 0;

// ---- Spill protection: system pause (2026-11-23) ----
// The afternoons of 2026-11-20 and 2026-11-22 FISHTANK's ultrasonic sensor stuck at ~12.6 cm (52 cm of
// water, "too full") while the tank was really draining. Chinampa believed it, kept the outflow solenoid
// open with the pump off, the fish tank lost ~12 cm and the sump overflowed for 1.5 h - and nobody was told.
// The sump sensor cannot be the check: in ~200 normal drain cycles (15-23 Nov) the sump reading never moved
// (16-17 cm) while the fish tank dropped 2-4 cm. A pure time limit can't be tight either: the solenoid stays
// open as long as the fish tank is in its band, up to 79 min (49 min of it with the pump off) on normal days.
// So the two sensors cover for each other, and a time cap is the last resort:
//  1. Fish follows the actuators: solenoid open + pump off -> the fish reading (distance) must grow
//     followMinCm() above its lowest value within followWindowSeconds() (alert 11); pump on + solenoid
//     closed -> it must shrink the same (alert 13). Both on -> not judged (the pump bursts for seconds while
//     the sump sits at its minimum). Catches a stuck fish sensor, a stuck solenoid/outlet, a dead pump.
//  2. Sump ceiling: the solenoid is held closed (alert 10) when the sump reading is at or under
//     sumpCeilingCm(). Catches a stuck fish sensor through the other sensor. A stuck SUMP sensor is bounded by
//     the fish tank's own min/max, which is what limits every normal drain.
//  3. Water budget for when both fail: one opening may spend at most maxDrainSeconds() draining a fish tank
//     that reads over-full (solenoid open, pump off, reading above the maximum) (alert 12).
// None of these limits is a constant: each is calculated from what Chinampa learns about its own tanks
// (see "Learned limits" below); until it has learned enough it uses starting values taken from 15-23 Nov.
// Alerts 11, 12 and 13 are a SYSTEM PAUSE: solenoid closed, pump off, kept in NVS across reboots, sent at
// once so Annabelle can raise it on the Emergency Channel. A pause from 11/13 ends by itself once the fish
// reading moves pauseReleaseCm() from where it stuck and both tanks have fresh, sensible data - unless it is
// the PAUSE_AUTO_RELEASE_MAX-th pause in 24 h (a policy, not a measurement). A 12 never ends by itself.
// ClearPause ends any pause.
// Also: a negative level (Daffodils send -99 for "no reading") is 0 = no reading (alerts 7/8) - before, -99
// counted as "fish tank too full" and opened the solenoid (2026-11-23 05:32); and sump records whose settings
// make no sense (height 29, min 0, max 0.3, reading 39 - ~125 on 21-23 Nov) are thrown away.
#define PAUSE_AUTO_RELEASE_MAX 3            // the 3rd pause within 24 h stays until ClearPause
#define ALERT_SUMP_HIGH 10
// 2026-11-29: the same hold before it has lasted followWindowSeconds(). Before, the hold showed no code at all
// (99) until then, and sump jitter kept restarting the window, so a closed solenoid looked like "no alert".
// Not an Emergency Channel code (DeviceEmergencyCodes only lists 10-14), so short pump-driven holds stay quiet.
#define ALERT_SUMP_HIGH_HOLDING 15
#define ALERT_PAUSE_FISH_NOT_DRAINING 11
#define ALERT_PAUSE_SOLENOID_TOO_LONG 12
#define ALERT_PAUSE_FISH_NOT_FILLING 13
uint8_t pauseCode = 0;                      // 0 = running, else 11/12/13 (persisted)
float pauseFish = 0;                        // the fish reading when the pause began
uint32_t pauseTimesMs[PAUSE_AUTO_RELEASE_MAX] = {0};  // when the last pauses began, for the 24 h count
uint16_t sumpRejectCount = 0;               // since boot
// Test alert (2026-11-23): alert code 14 for a few minutes, nothing else changes - TestAlert at the serial port,
// or DEVICE_COMMAND_TEST_ALERT from Annabelle's page / Paula. Tests the Emergency Channel without stopping
// the pump. 0 = none.
uint32_t testAlertUntilMs = 0;
void startTestAlert(uint8_t minutes, const char *who) {
  if (minutes == 0) minutes = 5;
  testAlertUntilMs = millis() + minutes * 60000UL;
  if (testAlertUntilMs == 0) testAlertUntilMs = 1;
  eventLog("test alert for " + String(minutes) + " min, asked by " + who);
}

// persisted so a power cycle does not quietly restart a system that stopped for a reason
void savePause() {
  Preferences p;
  if (!p.begin("chinpause", false)) return;
  p.putUChar("code", pauseCode);
  p.putFloat("fish", pauseFish);
  p.end();
}

void loadPauseSettings() {
  Preferences p;
  if (!p.begin("chinpause", true)) return;
  pauseCode = p.getUChar("code", 0);
  pauseFish = p.getFloat("fish", 0);
  p.end();
}

const char *pauseReason(uint8_t code) {
  switch (code) {
    case ALERT_PAUSE_FISH_NOT_DRAINING: return "fish tank level did not drop with the solenoid open";
    case ALERT_PAUSE_SOLENOID_TOO_LONG: return "solenoid open longer than the water budget";
    case ALERT_PAUSE_FISH_NOT_FILLING: return "fish tank level did not rise with the pump on";
  }
  return "";
}

// The sump's settings and reading are only usable if they describe a real tank: a height, a maximum
// above the minimum and below the height, and a reading (distance) no deeper than the tank.
bool sumpRecordPlausible(float measured, float height, float minimumLevel, float maximumLevel) {
  if (height <= 0) return false;
  if (maximumLevel <= minimumLevel) return false;
  if (maximumLevel >= height) return false;
  if (measured > height + 2) return false;
  return true;
}

void noteSumpReject(const char *source, float measured, float height, float minimumLevel, float maximumLevel) {
  sumpRejectCount++;
  // the first few, then every 20th, so the log shows where they come from without filling up
  if (sumpRejectCount <= 5 || sumpRejectCount % 20 == 0) {
    eventLog("sump record rejected (" + String(source) + ", #" + String(sumpRejectCount) + "): measured=" + String(measured) +
             " height=" + String(height) + " min=" + String(minimumLevel) + " max=" + String(maximumLevel));
  }
}
// LoRa receptions per source, logged every hour - shows whether the Sump's LoRa packets get
// through now that the radio goes back to receive right after repeating a packet.
uint16_t loraRxFish = 0, loraRxSump = 0, loraRxOther = 0;
uint8_t loraRxHour = 255;  // 255 = first hour after boot, partial, not logged

// ---- LoRa link health (2026-11-10) ----
// Annabelle receives the Sump (a metre away) reliably but Chinampa rarely. Instead of swapping
// antennas, Chinampa reports what it knows about its own link (LinkHealthRecord.h, the "LoRa
// Link-Health Diagnosis" doc): what became of every scheduled send, the idle-channel noise, how it
// hears Annabelle and its neighbours. It also answers the signal-survey ping (LinkAckRecord), so
// Paula's Signal Map can compare it with the Sump from the same spot.
#define LORA_TX_POWER_DBM 17
#define LORA_SPREADING_FACTOR 9
#define LORA_SEND_INTERVAL_MS 20000UL       // data packet every 20 s (was: at clock seconds 5/25/45, skipped if the loop was late)
#define LINK_HEALTH_GAP_MS 1000             // after the VitalSigns packet - Annabelle has one LoRa FIFO
#define DEVICE_COMMAND_MAX_CLOCK_DIFF_SEC 900  // as Daffodil: a ping more than 15 min off our clock is refused
LinkHealthState linkHealthState;            // always on, so plain RAM (a sleeping device would use RTC_DATA_ATTR)
LinkHealthTracker linkHealth(linkHealthState);
unsigned long lastLoraSendMs = 0;           // 0 = nothing sent since boot
unsigned long loraRxAtMs = 0;               // when the packet being processed arrived
bool linkHealthPending = false;
unsigned long linkHealthDueMs = 0;
uint32_t lastPingSenderTime = 0;
bool linkAckPending = false;
unsigned long linkAckDueMs = 0;
LinkAckRecord pendingLinkAck;
int wifiLastRssi = 0;                       // while connected; logged with a drop (RSSI reads 0 once down)
volatile bool loraDio0Fired = false;        // set by onLoraDio0(), handled at the top of loop()
ChinampaCommandData chinampaCommandData;
ChinampaConfigData chinampaConfigData;
bool isHost = true;
ChinampaData chinampaData;
Timer dsUploadTimer(30);
bool uploadToDigitalStables = false;
bool internetAvailable;
#define uS_TO_S_FACTOR 60000000 /* Conversion factor for micro seconds to minutes */
DataManager dataManager(Serial, LittleFS);

DigitalStablesData fishTankDSD, sumpTroughDSD;

RTCInfoRecord currentTimerRecord, lastReceptionRTCInfoRecord;

// ---- Learned limits (2026-11-23) ----
// The spill-protection limits are calculated from what Chinampa measures on its own tanks, only in normal
// operation (no pause, fresh readings), and kept in NVS ("chinlearn"):
//   fish noise       how far the fish reading jumps between readings while the solenoid and pump have been off 2 min
//   sump noise       how far the sump reading moves from one minute to the next in normal operation
//   follow gap       the longest a normal pump-off drain went without the fish reading moving followMinCm(),
//                    per day, last 7 days
//   sump low         the 1st percentile of the sump reading in normal operation (the pump kicks in at 11-14)
//   spill point      the sump reading that stopped moving while the fish tank kept draining (the sump spilling)
//   longest drain    the most minutes one normal opening spent draining an over-full fish tank, per day, 7 days
// From them:
//   followMinCm()         2 x fish noise (at least 1 cm)
//   followWindowSeconds() 1.5 x the longest follow gap of the last 7 days, at least 5 min
//   pauseReleaseCm()      followMinCm()
//   sumpCeilingCm()       sump low - 3 x sump noise, at least spill point + 2 x sump noise, at least the Sump's
//                         own height - maximum. Alert 10 goes to the Emergency Channel only once the hold has
//                         lasted followWindowSeconds() (the solenoid is held closed at once)
//   maxDrainSeconds()     1.5 x the longest normal over-full drain of the last 7 days, at least 30 min
// Until LEARN_MIN_DRAINS normal drains (fish side) / LEARN_MIN_SUMP_MINUTES minutes of sump readings have been
// seen, the starting values (START_*, from 15-23 Nov in this greenhouse) are used instead. GetLearned shows it
// all, ResetLearned starts again (e.g. after a new sensor or tank).
#define LEARN_MIN_DRAINS 20
#define LEARN_MIN_SUMP_MINUTES 1440
#define START_FISH_NOISE_CM 1.0
#define START_SUMP_NOISE_CM 1.0
#define START_FOLLOW_GAP_MIN 8.0          // longest no-progress stretch in a normal drain 15-19 Nov: 7.8 min
#define START_SUMP_CEILING_CM 10.0        // the sump spilled at 7-8 cm on 15, 20 and 22 Nov
#define START_LONGEST_OPENING_MIN 10.0    // an over-full fish tank drains back to its maximum in minutes
// how far the fish reading jumps "fuller" between readings with the pump off (p99.5 on 13 Nov - 2 Dec: 3.85 cm)
#define START_FISH_STEP_CM 4.0
float fishStepCm = START_FISH_STEP_CM;     // learned: see "Fish sensor plausibility"
// how fast the fish tank gets fuller while the pump runs (net of the open solenoid), cm/min between believed
// readings 30-180 s apart with the pump on all the time (13 Nov - 12 Dec: p90 2.32, p99 4.70, max 7.3).
// The p90 (a "typical fast" fill) is used to estimate the level between readings and stop the pump in time; the p99
// (the fastest fill) decides whether the pump can have made an over-full reading, for the drain check. (2026-12-12)
#define START_FISH_FILL_P90 2.3
#define START_FISH_FILL_P99 4.7
float fishFillP90 = START_FISH_FILL_P90;   // learned, NVS chinlearn/"fr9"
float fishFillP99 = START_FISH_FILL_P99;   // learned, NVS chinlearn/"fr99"
struct LearnedLimits {
  uint8_t version;
  float fishNoise, sumpNoise, sumpLow, spill;
  uint16_t drains;
  uint32_t sumpMinutes;
  uint32_t day[7];                         // day number (seconds / 86400) of each slot
  float dayLongestMin[7];                  // longest normal over-full drain (minutes) in one opening that day
  float dayFollowGapMin[7];                // longest normal drain stretch without the fish reading moving that day
};
LearnedLimits learned;
bool learnedDirty = false;
uint32_t relayActiveMs = 0;                // last time the solenoid or the pump was on
uint32_t lastFollowProgressMs = 0;         // last time the fish reading followed a drain

void resetLearned() {
  memset(&learned, 0, sizeof(learned));
  learned.version = 3;
  learned.fishNoise = START_FISH_NOISE_CM;
  learned.sumpNoise = START_SUMP_NOISE_CM;
  fishStepCm = START_FISH_STEP_CM;
  fishFillP90 = START_FISH_FILL_P90;
  fishFillP99 = START_FISH_FILL_P99;
  learnedDirty = true;
}

void loadLearned() {
  Preferences p;
  bool ok = p.begin("chinlearn", true) && p.getBytesLength("v1") == sizeof(learned) && p.getBytes("v1", &learned, sizeof(learned)) == sizeof(learned);
  // the fish step (2026-12-02) has its own key, so adding it did not reset what v5-v7 had learned
  float fj = p.begin("chinlearn", true) ? p.getFloat("fj", 0) : 0;
  // the fill rates (2026-12-12) have their own keys too
  float fr9 = p.begin("chinlearn", true) ? p.getFloat("fr9", 0) : 0;
  float fr99 = p.begin("chinlearn", true) ? p.getFloat("fr99", 0) : 0;
  p.end();
  if (!ok || learned.version != 3) resetLearned();
  if (fj > 0) fishStepCm = fj;
  if (fr9 > 0) fishFillP90 = fr9;
  if (fr99 > 0) fishFillP99 = fr99;
}

void saveLearned() {
  Preferences p;
  if (!p.begin("chinlearn", false)) return;
  p.putBytes("v1", &learned, sizeof(learned));
  p.putFloat("fj", fishStepCm);
  p.putFloat("fr9", fishFillP90);
  p.putFloat("fr99", fishFillP99);
  p.end();
  learnedDirty = false;
}

bool fishLearned() { return learned.drains >= LEARN_MIN_DRAINS; }
bool sumpLearned() { return learned.sumpMinutes >= LEARN_MIN_SUMP_MINUTES; }
float fishNoiseCm() { return fishLearned() ? (learned.fishNoise < 0.5f ? 0.5f : learned.fishNoise) : START_FISH_NOISE_CM; }
float sumpNoiseCm() { return sumpLearned() ? (learned.sumpNoise < 0.5f ? 0.5f : learned.sumpNoise) : START_SUMP_NOISE_CM; }
float followMinCm() { float m = 2 * fishNoiseCm(); return m < 1 ? 1 : m; }
float pauseReleaseCm() { return followMinCm(); }
uint32_t todayNumber() { return (uint32_t)(timeManager.getCurrentTimeInSeconds(currentTimerRecord) / 86400L); }

// the largest of a per-day value over the last 7 days (0 = none)
float last7DaysMax(const float *perDay) {
  uint32_t today = todayNumber();
  float m = 0;
  for (int i = 0; i < 7; i++) if (learned.day[i] != 0 && today - learned.day[i] < 7 && perDay[i] > m) m = perDay[i];
  return m;
}

float longestFollowGapMin() {
  float g = last7DaysMax(learned.dayFollowGapMin);
  return (fishLearned() && g > 0) ? g : START_FOLLOW_GAP_MIN;
}
uint32_t followWindowSeconds() {
  float w = 1.5f * longestFollowGapMin() * 60;
  return w < 300 ? 300 : (uint32_t)w;
}

// today's slot in the 7-day tables
int todaySlot() {
  uint32_t today = todayNumber();
  int slot = today % 7;
  if (learned.day[slot] != today) { learned.day[slot] = today; learned.dayLongestMin[slot] = 0; learned.dayFollowGapMin[slot] = 0; }
  return slot;
}

float longestOpeningMin() {
  float longest = last7DaysMax(learned.dayLongestMin);
  return (fishLearned() && longest > 0) ? longest : START_LONGEST_OPENING_MIN;
}
uint32_t maxDrainSeconds() {
  float s = 1.5f * longestOpeningMin() * 60;
  return s < 1800 ? 1800 : (uint32_t)s;
}

// the sump reading (distance) at or under which the solenoid may not feed the sump
float sumpCeilingCm() {
  float c = sumpLearned() ? learned.sumpLow - 3 * sumpNoiseCm() : START_SUMP_CEILING_CM;
  if (learned.spill > 0 && c < learned.spill + 2 * sumpNoiseCm()) c = learned.spill + 2 * sumpNoiseCm();
  float fromSettings = chinampaData.sumpTroughHeight - chinampaData.maximumSumpTroughLevel;
  if (c < fromSettings) c = fromSettings;
  return c < 3 ? 3 : c;
}

// a new fish tank reading (from its LoRa packet): noise, while nothing has run for 2 minutes
void learnFishReading(float v) {
  static float prev = 0;
  static uint32_t prevMs = 0;
  uint32_t nowMs = millis();
  bool idle = !chinampaData.fishtankoutflowsolenoidrelaystatus && !chinampaData.pumprelaystatus && nowMs - relayActiveMs > 120000UL;
  if (v > 0 && prev > 0 && idle && pauseCode == 0 && nowMs - prevMs < 120000UL) {
    float d = fabs(v - prev);
    if (d > 5) d = 5;                      // a wild jump is a fault, not noise
    learned.fishNoise += 0.02f * (d - learned.fishNoise);
    learnedDirty = true;
  }
  prev = v;
  prevMs = nowMs;
}

// once a minute with a fresh sump reading: noise, the low percentile, the spill point
void learnSumpMinute(float v, bool draining) {
  static float prev = 0;
  static float plateauMin = 0;
  static uint32_t plateauStartMs = 0;
  uint32_t nowMs = millis();
  if (pauseCode != 0 || v <= 0) { prev = 0; plateauStartMs = 0; return; }
  // only readings above the ceiling are "normal" (15-16 Nov the sump sat at 7-9 cm for a day)
  if (v > sumpCeilingCm()) {
    if (prev > 0) {
      float d = fabs(v - prev);
      if (d > 5) d = 5;
      learned.sumpNoise += 0.02f * (d - learned.sumpNoise);
    }
    // the 1st percentile: the pump starts when the sump rises, so normal readings dip to 11-14 cm
    if (learned.sumpMinutes == 0) learned.sumpLow = v;
    else if (v < learned.sumpLow) learned.sumpLow -= 0.02f * 0.99f;
    else learned.sumpLow += 0.02f * 0.01f;
    learned.sumpMinutes++;
  }
  prev = v;
  // spill point: draining, the fish tank still following, the sump low and no longer rising for 5 min
  if (draining && nowMs - lastFollowProgressMs < 180000UL && sumpLearned() && v < learned.sumpLow - 2 * sumpNoiseCm()) {
    if (plateauStartMs == 0 || v < plateauMin - 0.5f) { plateauMin = v; plateauStartMs = nowMs; }
    else if (nowMs - plateauStartMs >= 300000UL && (learned.spill == 0 || plateauMin > learned.spill)) {
      learned.spill = plateauMin;
      eventLog("learned the sump spill point: " + String(plateauMin) + " cm");
      saveLearned();
    }
  } else {
    plateauStartMs = 0;
  }
  learnedDirty = true;
}

// a pump-off drain took `ms` to move the fish reading followMinCm()
void learnFollowGap(uint32_t ms) {
  if (pauseCode != 0) return;
  int slot = todaySlot();
  float m = ms / 60000.0f;
  if (m > learned.dayFollowGapMin[slot]) { learned.dayFollowGapMin[slot] = m; learnedDirty = true; }
}

// a solenoid opening ended normally
void learnOpening(uint32_t drainMs) {
  if (drainMs < 60000UL || pauseCode != 0) return;
  if (learned.drains < 65535) learned.drains++;
  int slot = todaySlot();
  float m = drainMs / 60000.0f;
  if (m > learned.dayLongestMin[slot]) learned.dayLongestMin[slot] = m;
  learnedDirty = true;
}

// ---- Fish sensor plausibility (2026-12-02) ----
// Condensation on FISHTANK's ultrasonic sensor makes it read a fixed short distance ("too full", 9.6-13 cm)
// for minutes to a whole night: 20, 21, 22, 23, 27-28, 28, 29 Nov, 1 Dec and 2 Dec, mostly at night and
// in the morning, humidity 75-100 %. Chinampa believed it and drained a fish tank that was not over-full into
// the sump (2 Dec 07:51: 19.8 -> 11.0 in 98 s, the sump went 16 -> 5.7, past its maximum, before the
// ceiling hold closed the solenoid). But with the pump off the fish tank can only lose water, so a reading
// that says it got fuller is the sensor, not the water. Only readings that say "over-full" are judged - that is
// the reading that drains the fish tank; a stuck reading inside the band is caught by the follow check (11/13),
// and a tank filled by hand (22 Nov 08:00, 23 Nov 05:43: 33 -> 16-21 cm, pump off) must not stop the system.
// An over-full reading at least followMinCm() fuller than the trusted readings (the median of the last
// FISH_TRUST_N) that
//   A  is more than fishJumpLimitCm() fuller than them - pump on or off: 13 Nov - 2 Dec the pump-on jumps that
//      big into "over-full" landed on the stuck sensor's own 12.5/12.9 cm (22 Nov 15:22, the spill), or
//   B  comes from trusted readings that were not over-full, with the pump off for 2 min
// is not believed. While the pump runs, a reading that is neither is believed - unless one already was not:
// then it gets no verdict until the pump has been off 2 min (the pump is kept off for that). The first ones are only ignored: control keeps the last trusted reading (one-off spikes
// happen ~4 times a day). Once FISH_FAULT_READINGS of them in a row have lasted FISH_FAULT_SECONDS the sensor is
// faulty: solenoid closed, pump off, alert 17, and 16 (Emergency Channel) once it has lasted followWindowSeconds()
// - the same two steps as the sump hold (15 -> 10). The first believable reading ends it; ClearPause (serial,
// LoRa, web page) ends it and trusts the next reading whatever it is - e.g. after filling the tank by hand.
// Tested against 13 Nov - 2 Dec (the same rules in the Cerebellum's FishSensorPlausibility, replayed): all 24 stuck
// spells caught, the two hand refills not; the shortest faults (3-18 min) also sat at 12.4-13.7 cm.
// fishJumpLimitCm() = 2 x fishStepCm (the learned p99.5 of pump-off "fuller" steps between believed readings),
// at least 2 x followMinCm().
#define ALERT_FISH_SENSOR_FAULT 16
#define ALERT_FISH_SENSOR_SUSPECT 17
#define FISH_TRUST_N 5
#define FISH_TRUST_MAX_AGE_MS 600000UL     // trusted readings older than this are no reference (unless suspect)
#define FISH_PUMP_QUIET_MS 120000UL        // the pump must have been off this long to judge
#define FISH_FAULT_READINGS 3
#define FISH_FAULT_SECONDS 120
float fishTrusted[FISH_TRUST_N];
uint32_t fishTrustedMs[FISH_TRUST_N];
uint8_t fishTrustedCount = 0;              // how many slots are filled (newest last)
uint32_t fishSuspectSinceMs = 0;           // 0 = the last reading was believed
uint16_t fishSuspectReadings = 0;
float fishSuspectReading = 0;
String fishSuspectWhy = "";
bool fishFault = false;
uint32_t fishFaultSinceMs = 0;
uint32_t lastPumpOnMs = 0;
uint16_t fishSuspectEvents = 0, fishFaultEvents = 0;  // since boot
// 2026-12-12: how long the pump has run since the newest trusted reading / since the last fish reading of any kind
// (added up in readSensorData, cycle by cycle). On 11 Dec 16:14-16:20 and 12 Dec 09:39-09:49 the pump filled the tank
// past its maximum between readings (it fills up to 4-7 cm/min, readings come every 22 s - 2 min); the first over-full
// reading came after the pump had been off 2 min, so rule B called it the sensor, the fault closed the solenoid and the
// over-full tank could not drain for 3 h 20 min / 23 min.
// The rules still do not believe such a reading (replayed 13 Nov - 12 Dec: believing over-full readings after any
// pump run let 22 condensation spells through, e.g. 22 Nov 15:22 and 7-8 Dec at 12.4 cm). What changes is the answer:
// - fishLevelEstimateCm() stops the pump before the tank gets there (the last reading minus the learned p90 fill
//   rate x pump-on time since it);
// - "drain check": a reading not believed while the pump ran since the newest trusted reading may be real water, so
//   the solenoid stays open (pump off) for followWindowSeconds() from the first such reading - the time a normal drain
//   may take without the reading moving. Real water drains back into the band and the first reading there ends the
//   fault (rules judge only over-full readings); a condensation reading never leaves "over-full", and then the
//   solenoid closes as before (alert 16). The sump ceiling hold still closes the solenoid whatever this says.
//   Only when the pump can have done it: the newest trusted reading was at the maximum or below it (within
//   followMinCm()), and the reading is no fuller than that + followMinCm() + the learned p99 fill rate x pump-on
//   time. Replayed 13 Nov - 12 Dec: 5 of 60 faults get a drain check (3 short ones that ended in the band by themselves
//   within 6 min, 2 condensation spells); without the conditions 17 would, most of them condensation after a pump
//   burst of a few seconds (each would drain ~10 cm into the sump).
uint32_t pumpOnMsSinceTrusted = 0;
uint32_t pumpOnMsSinceFish = 0;
uint16_t fishPumpStopEvents = 0;           // since boot: the pump stopped on the estimate, before a reading said full
bool fishSuspectAfterPump = false;         // the readings not believed now came after the pump ran unseen
uint16_t fishDrainChecks = 0, fishDrainCheckPassed = 0;  // since boot
// Rule C (2026-12-12, v11): with the pump off the tank can only lose water, so an over-full reading clearly fuller than
// the emptiest reading believed since the pump stopped is the sensor - whatever the median of the trusted readings
// says. 12 Dec 18:21 a stuck 11.3 cm landed while the pump ran (4.4 cm, under the jump limit) and was trusted; then
// the sensor hopped 11.3/12.2 <-> 14.6/15.8, the median of the trusted readings sank under the maximum, rule B no
// longer applied, and at 18:50 Chinampa (v9) believed 11.3 and drained the tank for 8 min. Rule C would have caught
// 12.2 at 18:31 (14.6 had been seen at 18:22, pump off since ~18:19). Margin 2 x followMinCm() because readings jitter
// 2-3 cm during drains. Replay 13 Nov - 14 Dec (claude/replay_20261212/replay_v11.py 2q): 32 more not-believed spells
// (9 faults), all condensation/stuck values v10 believed (22 Nov 16:46 12.7 with the tank at 38-39, 8 Dec 04:10 2.5 h of
// 9.7-12.4 with the tank at 21-24, 12 Dec 17:43 and 18:49 11.3); the real overfills 11 Dec 15:58 / 12 Dec 09:39 unchanged.
float fishEmptiestSincePumpOff = 0;        // 0 = none yet (reset while the pump runs)

// the solenoid may stay open in a fish sensor suspect/fault: the drain check above is still running
bool fishDrainCheckOpen() {
  return fishSuspectSinceMs != 0 && fishSuspectAfterPump && millis() - fishSuspectSinceMs < followWindowSeconds() * 1000UL;
}

float fishJumpLimitCm() {
  float l = 2 * fishStepCm;
  float m = 2 * followMinCm();
  return l < m ? m : l;
}

// the median of the trusted readings, or 0 when there are too few (fresh enough) to judge against
float fishTrustedBaseline() {
  float v[FISH_TRUST_N];
  uint8_t n = 0;
  uint32_t nowMs = millis();
  for (uint8_t i = 0; i < fishTrustedCount; i++)
    if (fishSuspectSinceMs != 0 || nowMs - fishTrustedMs[i] <= FISH_TRUST_MAX_AGE_MS) v[n++] = fishTrusted[i];
  if (n < 3) return 0;
  for (uint8_t i = 1; i < n; i++)
    for (uint8_t j = i; j > 0 && v[j - 1] > v[j]; j--) { float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

void addFishTrusted(float v) {
  if (fishTrustedCount == FISH_TRUST_N) {
    memmove(fishTrusted, fishTrusted + 1, sizeof(float) * (FISH_TRUST_N - 1));
    memmove(fishTrustedMs, fishTrustedMs + 1, sizeof(uint32_t) * (FISH_TRUST_N - 1));
    fishTrustedCount--;
  }
  fishTrusted[fishTrustedCount] = v;
  fishTrustedMs[fishTrustedCount] = millis();
  fishTrustedCount++;
  pumpOnMsSinceTrusted = 0;
}

// the fish level (distance, cm) to control the pump with: the last reading, minus what the pump has typically
// (p90) added since it while running. Between readings the pump keeps filling; this stops it when the tank has
// probably reached its maximum instead of waiting up to 2 min for the next packet. (2026-12-12)
float fishLevelEstimateCm() {
  float h = chinampaData.fishTankMeasuredHeight;
  if (h <= 0 || pumpOnMsSinceFish == 0) return h;
  float e = h - fishFillP90 * pumpOnMsSinceFish / 60000.0f;
  return e < 0.1f ? 0.1f : e;
}

// a stochastic quantile step (the same slow learner as fishStepCm), clamped to sane bounds
void learnQuantile(float &q, float x, float p, float lr, float lo, float hi) {
  q += lr * (p - (x <= q ? 1.0f : 0.0f));
  if (q < lo) q = lo;
  if (q > hi) q = hi;
}

// v > 0 (a real reading). 1 = believable, 0 = not (sets why), -1 = no verdict (the pump ran in the last 2 min).
// Learns the pump-off step from believed readings.
#define FISH_VERDICT_OK 1
#define FISH_VERDICT_NOT_BELIEVED 0
#define FISH_VERDICT_NONE -1
int fishReadingVerdict(float v, String &why) {
  float base = fishTrustedBaseline();
  if (base <= 0) return FISH_VERDICT_OK;   // nothing to judge against
  bool pumpQuiet = !chinampaData.pumprelaystatus && millis() - lastPumpOnMs >= FISH_PUMP_QUIET_MS;
  float step = base - v;                   // > 0: looks fuller
  float over = chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel;
  bool overFull = over <= 0 || v <= over;  // settings unknown: judge every reading
  if (overFull && step >= followMinCm()) {
    if (step > fishJumpLimitCm()) {
      why = String(step, 1) + " cm fuller than " + String(base, 1) + " in one reading" + (pumpQuiet ? " with the pump off" : "") +
            " (limit " + String(fishJumpLimitCm(), 1) + ")";
      return FISH_VERDICT_NOT_BELIEVED;
    }
    if (pumpQuiet && over > 0 && base >= over) {
      why = "over-full (" + String(v, 1) + " < " + String(over, 1) + ") from " + String(base, 1) + " with the pump off";
      return FISH_VERDICT_NOT_BELIEVED;
    }
  }
  // C (v11): fuller than the emptiest reading believed since the pump stopped
  if (overFull && pumpQuiet && fishEmptiestSincePumpOff > 0 && fishEmptiestSincePumpOff - v >= 2 * followMinCm()) {
    why = String(fishEmptiestSincePumpOff - v, 1) + " cm fuller than " + String(fishEmptiestSincePumpOff, 1) +
          ", already seen since the pump stopped (pump off: the tank can only lose water)";
    return FISH_VERDICT_NOT_BELIEVED;
  }
  if (!pumpQuiet) return fishSuspectSinceMs != 0 ? FISH_VERDICT_NONE : FISH_VERDICT_OK;  // the pump may really have filled it
  if (fishSuspectSinceMs == 0 && pauseCode == 0) {
    // the p99.5 of the step, a slow stochastic quantile (0.05 cm per reading)
    fishStepCm += 0.05f * (0.995f - (step <= fishStepCm ? 1.0f : 0.0f));
    if (fishStepCm < 0.5f) fishStepCm = 0.5f;
    learnedDirty = true;
  }
  return FISH_VERDICT_OK;
}

// a new FISHTANK reading (-99 already turned into 0): what chinampaData.fishTankMeasuredHeight becomes
float acceptFishReading(float v) {
  String why;
  int verdict = v <= 0 ? FISH_VERDICT_OK : fishReadingVerdict(v, why);
  pumpOnMsSinceFish = 0;                   // a new reading: the estimate starts again from it
  if (verdict == FISH_VERDICT_NONE) return fishFault ? v : chinampaData.fishTankMeasuredHeight;  // wait for the pump to be off
  if (verdict == FISH_VERDICT_OK) {
    // learn the fill rates: believed readings 30-180 s after the newest trusted one, the pump on (nearly) all along
    if (v > 0 && fishTrustedCount > 0 && fishSuspectSinceMs == 0 && pauseCode == 0) {
      uint32_t dt = millis() - fishTrustedMs[fishTrustedCount - 1];
      if (dt >= 30000UL && dt <= 180000UL && pumpOnMsSinceTrusted >= dt * 9 / 10) {
        float rate = (fishTrusted[fishTrustedCount - 1] - v) * 60000.0f / dt;
        learnQuantile(fishFillP90, rate, 0.90f, 0.05f, 0.5f, 20.0f);
        learnQuantile(fishFillP99, rate, 0.99f, 0.05f, 1.0f, 30.0f);
        if (fishFillP99 < fishFillP90) fishFillP99 = fishFillP90;
        learnedDirty = true;
      }
    }
    if (fishSuspectSinceMs != 0) {
      if (fishSuspectAfterPump) fishDrainCheckPassed++;
      eventLog(String(fishFault ? "fish sensor fault ended" : "fish reading believable again") + ": " + String(v, 1) + " cm after " +
               String(fishSuspectReadings) + " readings like " + String(fishSuspectReading, 1) + " in " +
               String((millis() - fishSuspectSinceMs) / 1000UL) + " s" + (fishSuspectAfterPump ? " (drain check: real water)" : ""));
    }
    fishSuspectSinceMs = 0;
    fishSuspectAfterPump = false;
    fishSuspectReadings = 0;
    fishFault = false;
    // only once the pump is quiet: a reading landing in the first 2 min after the stop may be an old, pre-fill one
    if (v > 0 && !chinampaData.pumprelaystatus && millis() - lastPumpOnMs >= FISH_PUMP_QUIET_MS && v > fishEmptiestSincePumpOff)
      fishEmptiestSincePumpOff = v;
    if (v > 0) addFishTrusted(v);
    return v;
  }
  uint32_t nowMs = millis();
  if (fishSuspectSinceMs == 0) {
    fishSuspectSinceMs = nowMs;
    fishSuspectReadings = 0;
    fishSuspectEvents++;
    fishSuspectAfterPump = false;
    if (pumpOnMsSinceTrusted > 0 && fishTrustedCount > 0 && v > 0) {
      float newest = fishTrusted[fishTrustedCount - 1];
      float fullLine = chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel;
      float pumpCanAdd = followMinCm() + fishFillP99 * pumpOnMsSinceTrusted / 60000.0f;
      fishSuspectAfterPump = newest > fullLine - followMinCm() && newest - v <= pumpCanAdd;
    }
    if (fishSuspectAfterPump) fishDrainChecks++;
    eventLog("fish reading " + String(v, 1) + " not believed: " + why +
             (fishSuspectAfterPump ? " - the pump ran " + String(pumpOnMsSinceTrusted / 1000UL) + " s since the last trusted reading: drain check, solenoid open " +
                                     String(followWindowSeconds() / 60) + " min" : ""));
  }
  fishSuspectReadings++;
  fishSuspectReading = v;
  fishSuspectWhy = why;
  if (!fishFault && fishSuspectReadings >= FISH_FAULT_READINGS && nowMs - fishSuspectSinceMs >= FISH_FAULT_SECONDS * 1000UL) {
    fishFault = true;
    fishFaultSinceMs = nowMs;
    fishFaultEvents++;
    eventLog("FISH SENSOR FAULT: " + String(fishSuspectReadings) + " readings in " + String((nowMs - fishSuspectSinceMs) / 1000UL) +
             " s not believed (" + why + ") - " + (fishDrainCheckOpen() ? "pump off, solenoid open until the drain check ends" : "solenoid closed, pump off"));
  }
  // in a fault the record shows what the sensor says (alert 16/17 says it is not believed); before that, control
  // keeps the last trusted reading
  return fishFault ? v : chinampaData.fishTankMeasuredHeight;
}

// ClearPause: the next reading is trusted whatever it says (the tank may really have been filled by hand)
void clearFishFault(const String &who) {
  if (fishSuspectSinceMs != 0) eventLog("fish sensor fault cleared by " + who + " (reading " + String(fishSuspectReading, 1) + ")");
  fishSuspectSinceMs = 0;
  fishSuspectReadings = 0;
  fishFault = false;
  fishSuspectAfterPump = false;
  fishTrustedCount = 0;
  fishEmptiestSincePumpOff = 0;
}

String learnedReport() {
  return "fishNoise=" + String(fishNoiseCm(), 2) + " sumpNoise=" + String(sumpNoiseCm(), 2) + " followGap=" + String(longestFollowGapMin(), 1) +
         "min sumpLow=" + String(learned.sumpLow, 1) + " spill=" + String(learned.spill, 1) + " longestOpening=" + String(longestOpeningMin(), 1) +
         "min | drains=" + String(learned.drains) + "/" + String(LEARN_MIN_DRAINS) + (fishLearned() ? "" : " (fish: starting values)") +
         " sumpMinutes=" + String(learned.sumpMinutes) + "/" + String(LEARN_MIN_SUMP_MINUTES) + (sumpLearned() ? "" : " (sump: starting values)") +
         " | followMin=" + String(followMinCm(), 2) + "cm window=" + String(followWindowSeconds() / 60) + "min release=" + String(pauseReleaseCm(), 2) +
         "cm sumpCeiling=" + String(sumpCeilingCm(), 1) + "cm maxDrain=" + String(maxDrainSeconds() / 60) + "min" +
         " | fishStep=" + String(fishStepCm, 2) + "cm fishJumpLimit=" + String(fishJumpLimitCm(), 1) + "cm" +
         " | fillP90=" + String(fishFillP90, 2) + "cm/min fillP99=" + String(fishFillP99, 2) + "cm/min estimate=" +
         String(fishLevelEstimateCm(), 1) + "cm early pump stops=" + String(fishPumpStopEvents) + " drain checks=" + String(fishDrainCheckPassed) +
         "/" + String(fishDrainChecks) + " real" + (fishDrainCheckOpen() ? " (one running)" : "") +
         " | fishEmptiestSincePumpOff=" + String(fishEmptiestSincePumpOff, 1) + "cm";
}
uint8_t currentFunctionValue = 10;

ChinampaWifiManager wifiManager(Serial, LittleFS, timeManager, secretManager, chinampaData, chinampaConfigData);

float operatingStatus = 3;
bool wifiActive = false;
bool apActive = false;
long requestTempTime = 0;

TM1637Display display1(UI_CLK, UI1_DAT);
TM1637Display display2(UI_CLK, UI2_DAT);
CRGB leds[NUM_LEDS];
long lastTimeUpdateMillis = 0;
// (RTCInfoRecord currentTimerRecord, lastReceptionRTCInfoRecord: declared above the learned limits, which need the date)
#define TIME_RECORD_REFRESH_SECONDS 3
volatile bool clockTicked = false;
#define UNIQUE_ID_SIZE 8
unsigned long lastFlowReadTime = 0;
// Flow meter pulses per litre. 2026-11-12: no longer a fixed 63 - it is chinampaData.fishtankoutQFactor,
// kept in NVS ("ChinampaP"/"fishq") and set with the serial command SetFishQFactor#<pulses per litre>.
// 63 read 7.29 L/min against a measured 10 L/min.
float fishTankTotalOutflow = 0.0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

//String display1TempURL = "http://Tlaloc.local/TeleonomeServlet?formName=GetDeneWordValueByIdentity&identity=Tlaloc:Purpose:Sensor%20Data:Indoor%20Temperature:Indoor%20Temperature%20Data";
String display1TempURL = "http://192.168.1.117/TeleonomeServlet?formName=GetDeneWordValueByIdentity&identity=Tlaloc:Purpose:Sensor%20Data:Indoor%20Temperature:Indoor%20Temperature%20Data";
String timezone;

// The web page saved GPS coordinates (ChinampaWifiManager SetGPS, web server task): keep them, with the
// name and timezone already configured (2026-11-11 - before, SetGPS only changed RAM).
void onGpsSaved(float latitude, float longitude) {
  secretManager.saveDeviceConfig(String(chinampaData.devicename), String(chinampaData.deviceshortname), timezone, latitude, longitude);
}
/********************************************************************/

#define TEMPERATURE 27

#define MIN_HUMIDITY 60
#define MAX_HUMIDITY 70
/********************************************************************/
// Setup a oneWire instance to communicate with any OneWire devices
// (not just Maxim/Dallas temperature ICs)



volatile int flowMeterPulseCount = 0;
const float calibrationFactor = 63.0;  //for YF-G1
volatile bool loraReceived = false;
volatile int loraPacketSize = 0;

OneWire oneWire2(TEMPERATURE);
DallasTemperature microTempSensor(&oneWire2);



struct DisplayData {
  int value;
  int dp;
} displayData;

//
// interrupt functions
//



void IRAM_ATTR clockTick() {
  portENTER_CRITICAL_ISR(&mux);
  clockTicked = true;
  portEXIT_CRITICAL_ISR(&mux);
}


void IRAM_ATTR fishTankOutflowPulseCounter() {
  flowMeterPulseCount++;
}


//
// end of interrupt functions
//

//
// Lora Functions
//



void LoRa_rxMode() {
  LoRa.disableInvertIQ();  // normal mode
  LoRa.receive();          // set receive mode
}

void LoRa_txMode() {
  LoRa.idle();             // set standby mode
  LoRa.disableInvertIQ();  // normal mode
}

// DIO0 interrupt: only set a flag. arduino-LoRa's own LoRa.onReceive() handler reads the radio
// over SPI inside the interrupt, and SPI on ESP32 core 3.x takes a mutex, which must never be
// waited on in an ISR (Annabelle's xQueueSemaphoreTake assert PANIC, 2026-10-05). The packet is
// read in loop() with LoRa.parsePacket().
void IRAM_ATTR onLoraDio0() {
  loraDio0Fired = true;
}

void processLora(int packetSize) {
  if (packetSize == 0) return;  // if there's no packet, return
  Serial.println("Lora received " + String(packetSize));

  // Serial.println(" DigitalStablesData " + String(sizeof(DigitalStablesData)));
  //  Serial.println(" SeedlingMonitorData " + String(sizeof(SeedlingMonitorData)));

  if (packetSize == sizeof(DigitalStablesData)) {
    boolean validData = false;
    DigitalStablesData tempData;
    memset(&tempData, 0, sizeof(DigitalStablesData));
     LoRa.readBytes((uint8_t *)&tempData, sizeof(DigitalStablesData));

    // Relay with sentbyarray = "Chinamp" (2026-11-11). The checksum covers sentbyarray, so it is
    // recomputed after the stamp - before this every Daffodil packet Chinampa relayed failed
    // Annabelle's checksum, so Chinampa never worked as a relay. Only a packet that checked out as
    // received is relayed (recomputing a corrupted one's checksum would make it look good), and only
    // one heard first-hand: a packet that already carries a sentby was relayed by someone else, and
    // sending it again could bounce it between two relays.
    {
      const uint8_t *raw = (const uint8_t *)&tempData;
      size_t checksumOffset = offsetof(DigitalStablesData, checksum);
      uint8_t sum = 0;
      for (size_t i = 0; i < sizeof(DigitalStablesData); i++) if (i != checksumOffset) sum ^= raw[i];
      bool firstHand = true;
      for (int i = 0; i < 8; i++) if (tempData.sentbyarray[i] != 0) firstHand = false;
      if (sum == tempData.checksum && firstHand) {
        DigitalStablesData relayed = tempData;
        memcpy(relayed.sentbyarray, "Chinamp", 8);
        const uint8_t *r = (const uint8_t *)&relayed;
        sum = 0;
        for (size_t i = 0; i < sizeof(DigitalStablesData); i++) if (i != checksumOffset) sum ^= r[i];
        relayed.checksum = sum;
        sendDSDMessage(relayed);
      }
    }
   
    tempData.devicename[sizeof(tempData.devicename) - 1] = '\0';
    Serial.println("received from " + String(tempData.devicename));
    //  dataManager.printDigitalStablesData(tempData);

    Serial.print("Device name bytes: ");
    for (int i = 0; i < sizeof(tempData.devicename); i++) {
      Serial.print((int)tempData.devicename[i]);
      Serial.print(" ");
    }
    Serial.println();

    Serial.print("Device name length: ");
    Serial.println(strlen(tempData.devicename));

    if (strncmp(tempData.devicename, "FISHTANK", 8) == 0) loraRxFish++;
    else if (strcmp(tempData.devicename, "SumpTrough") == 0) loraRxSump++;
    else loraRxOther++;
    noteNeighbour(tempData.serialnumberarray, LoRa.packetRssi(), LoRa.packetSnr());

    if (strncmp(tempData.devicename, "FISHTANK", 8) == 0) {
      chinampaData.previousFishTankMeasuredHeight = fishTankDSD.measuredHeight;
      memcpy(&fishTankDSD, &tempData, sizeof(DigitalStablesData));

      float difference = abs(chinampaData.fishTankMeasuredHeight - chinampaData.previousFishTankMeasuredHeight);
      float tenPercentThreshold = chinampaData.previousFishTankMeasuredHeight * 0.10;
      if (difference > tenPercentThreshold) {
        chinampaData.sensorstatus[1] = true;
      } else {
        chinampaData.sensorstatus[1] = false;
      }
      validData = true;
      fishTankDSD.rssi = LoRa.packetRssi();
      fishTankDSD.snr = LoRa.packetSnr();

      dataManager.storeDigitalStablesData(fishTankDSD);
      chinampaData.secondsSinceLastFishTankData = 0;
      chinampaData.minimumFishTankLevel = fishTankDSD.troughlevelminimumcm;
      chinampaData.maximumFishTankLevel = fishTankDSD.troughlevelmaximumcm;
      chinampaData.fishTankHeight = fishTankDSD.maximumScepticHeight;
      // -99 = the Daffodil got no reading; 0 is Chinampa's "no reading" (alert 7)
      {
        float raw = fishTankDSD.measuredHeight < 0 ? 0 : fishTankDSD.measuredHeight;
        bool wasSuspect = fishSuspectSinceMs != 0;
        chinampaData.fishTankMeasuredHeight = acceptFishReading(raw);  // 2026-12-02: see "Fish sensor plausibility"
        if (fishSuspectSinceMs == 0) learnFishReading(raw);
        else if (!wasSuspect) Serial.println("fish reading " + String(raw) + " not believed: " + fishSuspectWhy);
      }

      Serial.println("Data received from FishTank fishTankMeasuredHeight=" + String(chinampaData.fishTankMeasuredHeight));
      leds[3] = CRGB(0, 255, 0);
      FastLED.show();
    } else if (strcmp(tempData.devicename, "SumpTrough") == 0 &&
               !sumpRecordPlausible(tempData.measuredHeight, tempData.maximumScepticHeight,
                                    tempData.troughlevelminimumcm, tempData.troughlevelmaximumcm)) {
      noteSumpReject("LoRa", tempData.measuredHeight, tempData.maximumScepticHeight,
                     tempData.troughlevelminimumcm, tempData.troughlevelmaximumcm);
    } else if (strcmp(tempData.devicename, "SumpTrough") == 0) {
      chinampaData.previousSumpTroughMeasuredHeight = sumpTroughDSD.measuredHeight;
      memcpy(&sumpTroughDSD, &tempData, sizeof(DigitalStablesData));
      // dataManager.printDigitalStablesData(tempData);
      float difference = abs(chinampaData.sumpTroughMeasuredHeight - chinampaData.previousSumpTroughMeasuredHeight);
      float tenPercentThreshold = chinampaData.previousSumpTroughMeasuredHeight * 0.10;
      if (difference > tenPercentThreshold) {
        chinampaData.sensorstatus[2] = true;
      } else {
        chinampaData.sensorstatus[2] = false;
      }
      sumpTroughDSD.rssi = LoRa.packetRssi();
      sumpTroughDSD.snr = LoRa.packetSnr();
      validData = true;
      chinampaData.secondsSinceLastSumpTroughData = 0;
      chinampaData.minimumSumpTroughLevel = sumpTroughDSD.troughlevelminimumcm;
      chinampaData.maximumSumpTroughLevel = sumpTroughDSD.troughlevelmaximumcm;
      chinampaData.sumpTroughMeasuredHeight = sumpTroughDSD.measuredHeight < 0 ? 0 : sumpTroughDSD.measuredHeight;
      chinampaData.sumpTroughHeight = sumpTroughDSD.maximumScepticHeight;
      chinampaData.outdoortemperature = sumpTroughDSD.outdoortemperature;
      chinampaData.outdoorhumidity = sumpTroughDSD.outdoorhumidity;
      chinampaData.lux = 0;  // lux removed from DigitalStablesData 2026-09-01; field kept so ChinampaData stays 248 bytes
      
      Serial.println("Data received from SumpTrough sumpTroughMeasuredHeight=" + String(chinampaData.sumpTroughMeasuredHeight));
      leds[4] = CRGB(0, 255, 0);
      FastLED.show();
    }
    if (validData) {
      long messageReceivedTime = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
      lastReceptionRTCInfoRecord.year = currentTimerRecord.year;
      lastReceptionRTCInfoRecord.month = currentTimerRecord.month;
      lastReceptionRTCInfoRecord.date = currentTimerRecord.date;
      lastReceptionRTCInfoRecord.hour = currentTimerRecord.hour;
      lastReceptionRTCInfoRecord.minute = currentTimerRecord.minute;
      lastReceptionRTCInfoRecord.second = currentTimerRecord.second;
      FastLED.show();
    } else {
    }
  } else if (packetSize == sizeof(WeatherForecastUpdate) || packetSize == sizeof(WeatherForecast8Update)) {
    // Annabelle's forecast: Chinampa doesn't use it, but how strongly it arrives is the downlink
    // half of the Annabelle <-> Chinampa link (LinkHealthRecord.gateway*, LinkAckRecord.gateway*).
    noteGatewayPacket(LoRa.packetRssi(), LoRa.packetSnr());
  } else if (packetSize == sizeof(DeviceCommandRecord)) {
    DeviceCommandRecord c;
    LoRa.readBytes((uint8_t *)&c, sizeof(c));
    if (isBroadcastPing(c.serialnumberarray, c.command)) handlePing(c, LoRa.packetRssi(), LoRa.packetSnr());
    else acceptDeviceCommand(c);
  }
}

// ---- Is the channel busy? (2026-11-10) ----
// Until now: busy when 4 RSSI readings averaged above a fixed -85 dBm. RSSI is ANY energy on 433 MHz -
// pump motors, relays and other greenhouse noise count as much as a LoRa radio - so a noisy greenhouse
// made almost every send back off 5 times and then be dropped without a trace, while the LED still
// went blue. Now:
//   1. the SX1276's own Channel Activity Detection: it looks for a LoRa preamble, which noise doesn't
//      have (~4.4 ms at SF9 / 125 kHz). The library has no CAD call, so its registers are reached
//      directly, over the same SPI bus with the library's own settings (LoRa.cpp singleTransfer).
//   2. CAD can miss a packet already past its preamble, so a strong reading still counts as busy -
//      but against the noise floor this radio actually measures (noiseFloorDbm, learned once a second
//      while idle), not a fixed -85: busy above max(-85, floor + 12 dB).
// And sendMessage() no longer drops the packet when the channel stays busy (see there).
#define CAD_TIMEOUT_MS 50
#define BUSY_MARGIN_DB 12
float noiseFloorDbm = -110;    // smoothed idle-channel RSSI, updated by noteNoiseFloor()

uint8_t loraReadReg(uint8_t address) {
  digitalWrite(LoRa_SS, LOW);
  SPI.beginTransaction(SPISettings(LORA_DEFAULT_SPI_FREQUENCY, MSBFIRST, SPI_MODE0));
  SPI.transfer(address & 0x7f);
  uint8_t v = SPI.transfer(0x00);
  SPI.endTransaction();
  digitalWrite(LoRa_SS, HIGH);
  return v;
}

void loraWriteReg(uint8_t address, uint8_t value) {
  digitalWrite(LoRa_SS, LOW);
  SPI.beginTransaction(SPISettings(LORA_DEFAULT_SPI_FREQUENCY, MSBFIRST, SPI_MODE0));
  SPI.transfer(address | 0x80);
  SPI.transfer(value);
  SPI.endTransaction();
  digitalWrite(LoRa_SS, HIGH);
}

// 1 = a LoRa transmission is on the air, 0 = none, -1 = the radio never reported CAD done.
// Leaves the radio in standby.
int loraChannelActivity() {
  LoRa.idle();                                                      // CAD starts from standby
  loraWriteReg(REG_IRQ_FLAGS, IRQ_CAD_DONE_MASK | IRQ_CAD_DETECTED_MASK);
  loraWriteReg(REG_OP_MODE, MODE_CAD);
  unsigned long start = millis();
  uint8_t flags = 0;
  while (!((flags = loraReadReg(REG_IRQ_FLAGS)) & IRQ_CAD_DONE_MASK)) {
    if (millis() - start > CAD_TIMEOUT_MS) {
      LoRa.idle();
      return -1;
    }
  }
  loraWriteReg(REG_IRQ_FLAGS, IRQ_CAD_DONE_MASK | IRQ_CAD_DETECTED_MASK);
  LoRa.idle();
  return (flags & IRQ_CAD_DETECTED_MASK) ? 1 : 0;
}

// Once a second with the idle-channel sample (loop): a slow average, so a packet arriving during a
// sample barely moves it, and samples well above it (a packet) are left out altogether.
void noteNoiseFloor(int rssi) {
  if (rssi > noiseFloorDbm + 20) return;
  noiseFloorDbm += (rssi - noiseFloorDbm) * 0.05f;
}

float busyThresholdDbm() {
  float t = noiseFloorDbm + BUSY_MARGIN_DB;
  return t > RSSI_THRESHOLD ? t : RSSI_THRESHOLD;
}

LoRaError performCAD() {
  if (!loraActive) {
    return LORA_INIT_FAILED;
  }
  int cad = loraChannelActivity();
  if (cad < 0) Serial.println("CAD: no answer from the radio - going by RSSI only");

  LoRa.receive();
  delay(1);  // let the receiver settle before reading RSSI
  const int SAMPLES = 4;
  float rssiSum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    rssiSum += LoRa.rssi();
    delayMicroseconds(500);
  }
  avgRssi = rssiSum / SAMPLES;
  LoRa.idle();

  if (cad == 1 || avgRssi > busyThresholdDbm()) {
    return LORA_CHANNEL_BUSY;
  }
  errorManager.clearLoRaError(LORA_CHANNEL_BUSY);
  return LORA_OK;
}

LoRaError performCAD1() {
  if (!loraActive) {
    errorManager.setLoRaError(LORA_INIT_FAILED);
    return LORA_INIT_FAILED;
  }

  // Multiple RSSI checks with averaging
  const int SAMPLES = 3;
  const int CHECK_DELAY = 2;  // ms between samples
  float rssiSum = 0;
  // First set of samples
  LoRa.idle();
  LoRa.receive();

  for (int i = 0; i < SAMPLES; i++) {
    rssiSum += LoRa.rssi();
    delay(CHECK_DELAY);
  }

  avgRssi = rssiSum / SAMPLES;

  // If average RSSI is above threshold, channel is busy
  if (avgRssi > RSSI_THRESHOLD) {
    LoRa.idle();
    errorManager.setLoRaError(LORA_CHANNEL_BUSY);
    return LORA_CHANNEL_BUSY;
  }

  // Double-check with a second set of samples
  rssiSum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    rssiSum += LoRa.rssi();
    delay(CHECK_DELAY);
  }

  avgRssi = rssiSum / SAMPLES;
  LoRa.idle();

  Serial.print("checkcad, avgRssi=");
  Serial.print(avgRssi);
  if (avgRssi > RSSI_THRESHOLD) {
    // errorMgr.setLoRaError(LORA_CHANNEL_BUSY, avgRssi);
    return LORA_CHANNEL_BUSY;
  }

  errorManager.clearLoRaError(LORA_CHANNEL_BUSY);  // Clear any previous channel busy error
  return LORA_OK;
}

void sendDSDMessage(DigitalStablesData digitalStablesData) {
  LoRa.beginPacket();  // start packet
  LoRa.write((uint8_t *)&digitalStablesData, sizeof(DigitalStablesData));
  LoRa.endPacket();  // finish packet and send it
  loraDio0Fired = false;  // that was TX done, not a packet (LinkHealthTracker::noteRxCrcError)
  msgCount++;        // increment message ID
  LoRa_txMode();
}

void sendMessage() {
  uint8_t result = 99;
  int retries = 0;
  boolean keepGoing = true;
  long startsendingtime = millis();
  bool sendAnyway = false;  // 2026-11-10: busy on every check -> send regardless, don't drop it
  linkHealth.noteSendScheduled();

  // 1. SWITCH TO TX MODE
  LoRa_txMode();

  while (keepGoing) {
    // Check if the channel is clear
    cadResult = sendAnyway ? LORA_OK : performCAD();

    if (cadResult == LORA_OK) {
      // 2. TRANSMIT ONCE (The original code sent twice, causing "deafness")
      LoRa.beginPacket();
      // Send the rebroadcast data
      LoRa.write((uint8_t *)&chinampaData, sizeof(ChinampaData));
      
      // Use false (blocking) to ensure transmission finishes before we switch back to RX
      vitalSigns.beginTx(nullptr);  // no current sensor: duration + failure count only
      bool txOk = LoRa.endPacket(false);
      loraDio0Fired = false;  // TX done, not a packet
      vitalSigns.endTx(txOk);
      if (!txOk) {
        result = LORA_TX_FAILED;
      } else {
        result = LORA_OK;
        msgCount++; // Only increment if actually sent
      }
      
     
      keepGoing = false;
    } 
    else if (cadResult == LORA_CHANNEL_BUSY) {
      // 3. CHANNEL BUSY HANDLING
      // If the Fish Tank or Sump is currently talking, we wait a moment
      linkHealth.noteBusy(avgRssi);
      retries++;
      if (retries < MAX_RETRIES) {
        int backoff = random(MIN_BACKOFF, MAX_BACKOFF); // Keep backoff short for responsiveness
       // if(debug) Serial.println("Channel busy, retrying in " + String(backoff) + "ms");
        delay(backoff);
      } else {
        // 2026-11-10: busy on all MAX_RETRIES checks. It used to give up here, silently - the data
        // packet was lost. Now it goes out anyway: a rare collision costs less than a certain loss
        // (LoRaWAN devices never listen first at all). Counted, so the diagnosis still sees it.
        linkHealth.noteBusyExhausted();
        sendAnyway = true;
      }
    } else {
      // Hardware error
      result = cadResult;
      keepGoing = false;
    }
  }

  // 2026-11-10: every outcome is counted - a send abandoned on a busy channel used to vanish
  if (result == LORA_OK) {
    linkHealth.noteSendResult(LINK_HEALTH_SENT);
  } else {
    linkHealth.noteSendResult(LINK_HEALTH_FAILED);
  }

  // 4. RETURN TO RECEIVE MODE IMMEDIATELY
  // This is vital so we don't miss the next incoming sensor packet
  LoRa_rxMode();
}

// ---- Link health helpers (2026-11-10) ----

uint32_t linkHealthNowSec() {
  return millis() / 1000;  // always on: millis() is the clock (wraps after 49 days, ages only)
}

void noteGatewayPacket(int rssi, float snr) {
  linkHealth.noteGateway(rssi, snr, linkHealthNowSec());
}

void noteNeighbour(const uint8_t *serial, int rssi, float snr) {
  linkHealth.noteNeighbour(serial, rssi, snr, linkHealthNowSec());
}

// Sends one record with the same busy-channel check as the data packet, then back to receive.
bool sendLoraRecord(const uint8_t *data, size_t len) {
  LoRa_txMode();
  bool sent = false;
  for (int retries = 0; retries < MAX_RETRIES && !sent; retries++) {
    LoRaError r = performCAD();
    if (r == LORA_OK) {
      LoRa.beginPacket();
      LoRa.write(data, len);
      sent = LoRa.endPacket(false);
      loraDio0Fired = false;  // TX done, not a packet
      break;
    } else if (r == LORA_CHANNEL_BUSY) {
      linkHealth.noteBusy(avgRssi);
      delay(random(MIN_BACKOFF, MAX_BACKOFF));
    } else {
      break;
    }
  }
  LoRa_rxMode();
  return sent;
}

void sendLinkHealth() {
  LinkHealthRecord r = linkHealth.build(linkHealthNowSec(), millis() / 1000);
  memcpy(r.serialnumberarray, chinampaData.serialnumberarray, 8);
  r.totpcode = secretManager.generateCode();
  linkHealthSeal(r);
  bool sent = sendLoraRecord((const uint8_t *)&r, sizeof(r));
  Serial.printf("LinkHealth #%u %s\n", r.seq, sent ? "sent" : "not sent (channel busy)");
}

// A command for this Chinampa from Annabelle's page or Paula (2026-11-23): checked as Daffodil does
// (Daffodil.ino acceptDeviceCommand) - checksum, this unit's serial, the code for senderTime, the clock within
// 15 min, and a senderTime later than the last one accepted from that sender (kept in NVS, no replays).
// DEVICE_COMMAND_CLEAR_PAUSE = ClearPause over LoRa. The sender sees it worked in the next record (no pause code).
bool acceptDeviceCommand(const DeviceCommandRecord &c) {
  if (deviceCommandChecksum(c) != c.checksum) return false;
  if (memcmp(c.serialnumberarray, chinampaData.serialnumberarray, 8) != 0) return false;  // another unit's
  if (c.senderTime == 0 || secretManager.generateCodeAt(c.senderTime) != c.totpcode) {
    Serial.println("command: code does not match senderTime");
    return false;
  }
  long now = timeManager.getTimeForCodeGeneration(currentTimerRecord);
  if (labs((long)c.senderTime - now) > DEVICE_COMMAND_MAX_CLOCK_DIFF_SEC) {
    Serial.printf("command: sender clock %ld s off\n", (long)c.senderTime - now);
    return false;
  }
  char key[12];
  snprintf(key, sizeof(key), "lastCmd%u", c.sender);
  Preferences prefs;
  prefs.begin("chincmd", false);
  uint32_t last = prefs.getUInt(key, 0);
  if (c.senderTime <= last) {
    prefs.end();
    // a resend of a command already done is normal (the sender resends until it sees the result)
    if ((c.command == DEVICE_COMMAND_CLEAR_PAUSE && pauseCode == 0) || (c.command == DEVICE_COMMAND_TEST_ALERT && testAlertUntilMs)) sendMessage();
    return false;
  }
  prefs.putUInt(key, c.senderTime);
  prefs.end();
  if (c.command == DEVICE_COMMAND_TEST_ALERT) {
    startTestAlert(c.minutes, c.sender == DEVICE_COMMAND_SENDER_ANNABELLE ? "Annabelle" : c.sender == DEVICE_COMMAND_SENDER_PAULA ? "Paula" : "LoRa");
    if (pauseCode == 0) {
      chinampaData.alertstatus = true;
      chinampaData.alertcode = CHINAMPA_ALERT_TEST;
    }
    sendMessage();                           // the sender sees code 14 at once
    return true;
  }
  if (c.command == DEVICE_COMMAND_CLEAR_PAUSE) {
    const char *who = c.sender == DEVICE_COMMAND_SENDER_ANNABELLE ? "Annabelle" : c.sender == DEVICE_COMMAND_SENDER_PAULA ? "Paula" : "LoRa";
    if (pauseCode != 0) eventLog("system pause " + String(pauseCode) + " cleared by " + who + " over LoRa (fish reading " + String(chinampaData.fishTankMeasuredHeight) + ")");
    clearFishFault(String(who) + " over LoRa");
    pauseCode = 0;
    savePause();
    chinampaData.alertcode = 99;
    sendMessage();                           // the sender sees the result at once
    return true;
  }
  return false;
}

// Paula's (or Annabelle's) signal-survey ping - answered as Daffodil does (Daffodil.ino handlePing):
// checked like a command (checksum, code for senderTime, clock within 15 min, newer than the last),
// answered with a LinkAckRecord in this device's own slot so answers don't collide.
void handlePing(const DeviceCommandRecord &c, int rssi, float snr) {
  if (deviceCommandChecksum(c) != c.checksum) return;
  if (c.senderTime == 0 || secretManager.generateCodeAt(c.senderTime) != c.totpcode) {
    Serial.println("ping: code does not match senderTime");
    return;
  }
  long now = timeManager.getTimeForCodeGeneration(currentTimerRecord);
  if (labs((long)c.senderTime - now) > DEVICE_COMMAND_MAX_CLOCK_DIFF_SEC) {
    Serial.printf("ping: sender clock %ld s off\n", (long)c.senderTime - now);
    return;
  }
  if (c.senderTime <= lastPingSenderTime) return;  // the same ping again
  lastPingSenderTime = c.senderTime;
  LinkAckRecord a;
  a.probeTime = c.senderTime;
  a.probeSeq = (uint16_t)(c.reserved[0] | (c.reserved[1] << 8));
  memcpy(a.serialnumberarray, chinampaData.serialnumberarray, 8);
  for (size_t i = 0; i < sizeof(a.devicename) - 1 && i < sizeof(chinampaData.devicename) && chinampaData.devicename[i]; i++) {
    a.devicename[i] = chinampaData.devicename[i];
  }
  a.kind = LINK_ACK_KIND_CHINAMPA;
  a.probeRssi = (int16_t)rssi;
  a.probeSnrQ = (int8_t)lroundf(snr * 4);
  int16_t gRssi;
  int8_t gSnrQ;
  uint16_t gAge;
  if (linkHealth.gateway(gRssi, gSnrQ, gAge, linkHealthNowSec())) {
    a.gatewayRssi = gRssi;
    a.gatewaySnrQ = gSnrQ;
    a.gatewayAgeSec = gAge;
  }
  a.latitude = chinampaData.latitude;
  a.longitude = chinampaData.longitude;
  linkAckSeal(a);
  pendingLinkAck = a;
  linkAckDueMs = loraRxAtMs + linkAckDelayMs(a.serialnumberarray, false);  // from arrival
  linkAckPending = true;
  Serial.printf("ping #%u heard at %d dBm - answering\n", a.probeSeq, rssi);
}

// Called every loop(): the ping answer once its slot has come, the LinkHealthRecord once the gap
// after VitalSigns has passed.
void sendPendingLoraRecords() {
  if (!loraActive) return;
  if (linkAckPending && (int32_t)(millis() - linkAckDueMs) >= 0) {
    linkAckPending = false;
    sendLoraRecord((const uint8_t *)&pendingLinkAck, sizeof(pendingLinkAck));
  }
  if (linkHealthPending && (int32_t)(millis() - linkHealthDueMs) >= 0) {
    linkHealthPending = false;
    sendLinkHealth();
  }
}

void sendMessage11() {
  // REMOVE the first LoRa.beginPacket/endPacket block entirely.
  
  uint8_t result = 99;
  int retries = 0;
  boolean keepGoing = true;
  LoRa_txMode();
  while (keepGoing) {
    cadResult = performCAD();
    if (cadResult == LORA_OK) {
      LoRa.beginPacket();
      LoRa.write((uint8_t *)&chinampaData, sizeof(ChinampaData));
      LoRa.endPacket(true); // true = async
      result = LORA_OK;
      keepGoing = false;
    } else {
      // If busy, don't use long delays. 
      // A 600s gap in your data suggests this loop is getting stuck.
      retries++;
      if(retries >= MAX_RETRIES) keepGoing = false;
      delay(random(50, 200)); // Keep backoff short for a 3m distance
    }
  }

  // CRITICAL: Immediately return to listening
  LoRa_rxMode(); 
}
void sendMessage1() {
  LoRa.beginPacket();  // start packet
  LoRa.write((uint8_t *)&chinampaData, sizeof(ChinampaData));
  LoRa.endPacket();  // finish packet and send it
  msgCount++;        // increment message ID



  LoRa_txMode();
  uint8_t result = 99;
  int retries = 0;
  boolean keepGoing = true;
  long startsendingtime = millis();
  while (keepGoing) {
    cadResult = performCAD();
    if (cadResult == LORA_OK) {
      // Channel is clear, attempt transmission
      LoRa.beginPacket();
      // Send the provided data object
      LoRa.write((uint8_t *)&chinampaData, sizeof(ChinampaData));
      if (!LoRa.endPacket(true)) {
        result = LORA_TX_FAILED;
      } else {
        result = LORA_OK;
      }
      Serial.print("took ");
      Serial.print(millis() - startsendingtime);
      keepGoing = false;
    } else if (cadResult != LORA_CHANNEL_BUSY) {
      // If error is not due to busy channel, return the error
      result = cadResult;
      int backoff = random(MIN_BACKOFF * (1 << retries), MAX_BACKOFF * (1 << retries));

      Serial.print("Channel busy, retry ");
      Serial.print(retries + 1);
      Serial.print(" of ");
      Serial.print(MAX_RETRIES);
      Serial.print(". Waiting ");
      Serial.print(backoff);
      Serial.println("ms");
      // Channel is busy, implement exponential backoff
      delay(backoff);
      retries++;
      keepGoing = retries < MAX_RETRIES;
    }
  }

  if (result == 99) {
    result = LORA_MAX_RETRIES_REACHED;
  }

  Serial.print(" ,Lora returns ");
  Serial.println(result);
  delay(500);
  LoRa_rxMode();
}

//
// End of Lora Functions
//

//int processDisplayValue1(String displayURL, struct DisplayData *displayData) {
//  int value = 0;
//  bool debug = false;
//  // Serial.print("getting data for ");
//  //  Serial.println(displayURL);
//
//  String displayValue = "";//wifiManager.getTeleonomeData(displayURL, debug);
//  //   Serial.print("received ");
//  //  Serial.print(displayValue);
//  if (displayValue.indexOf("Error") > 0) {
//    value = 9999;
//  } else {
//    jsonData = JSON.parse(displayValue);
//    if (jsonData["Value Type"] == JSONVar("int")) {
//      auto val = (const char *)jsonData["Value"];
//      if (val == NULL) {
//        value = (int)jsonData["Value"];
//      } else {
//        String s((const char *)jsonData["Value"]);
//        value = s.toInt();
//      }
//      displayData->dp = -1;
//      Serial.print("int value= ");
//      Serial.println(value);
//    } else if (jsonData["Value Type"] == JSONVar("double")) {
//      auto val = (const char *)jsonData["Value"];
//      if (val == NULL) {
//        double valueF = (double)jsonData["Value"];
//        if (valueF == (int)valueF) {
//          value = (int)valueF;
//          displayData->dp = -1;
//        } else {
//          value = (int)(100 * valueF);
//          displayData->dp = 1;
//        }
//      } else {
//        String s((const char *)jsonData["Value"]);
//        float valueF = s.toFloat();
//        if (valueF == (int)valueF) {
//          value = (int)valueF;
//          displayData->dp = -1;
//        } else {
//          value = (int)(100 * valueF);
//          displayData->dp = 1;
//        }
//      }
//    } else {
//      value = 9997;
//      displayData->dp = -1;
//    }
//  }
//  displayData->value = value;
//
//  return value;
//}


int processDisplayValue(double valueF, struct DisplayData *displayData) {
  int value = 0;

  if (valueF == (int)valueF) {
    value = (int)valueF;
    displayData->dp = -1;
  } else {
    value = (int)(100 * valueF);
    displayData->dp = 1;
  }
  displayData->value = value;

  return value;
}


void readSensorData() {

  // The pull writes straight into chinampaData; keep the previous sump values so a record that makes
  // no sense can be undone (see sumpRecordPlausible).
  float prevSumpMeasured = chinampaData.sumpTroughMeasuredHeight, prevSumpHeight = chinampaData.sumpTroughHeight;
  float prevSumpMin = chinampaData.minimumSumpTroughLevel, prevSumpMax = chinampaData.maximumSumpTroughLevel;
  int prevSumpSeconds = chinampaData.secondsSinceLastSumpTroughData;
  bool gotData = wifiManager.pullSumpDataViaWifi();
  bool sumpRejected = false;
  if (gotData && !sumpRecordPlausible(chinampaData.sumpTroughMeasuredHeight, chinampaData.sumpTroughHeight,
                                      chinampaData.minimumSumpTroughLevel, chinampaData.maximumSumpTroughLevel)) {
    noteSumpReject("WiFi", chinampaData.sumpTroughMeasuredHeight, chinampaData.sumpTroughHeight,
                   chinampaData.minimumSumpTroughLevel, chinampaData.maximumSumpTroughLevel);
    chinampaData.sumpTroughMeasuredHeight = prevSumpMeasured;
    chinampaData.sumpTroughHeight = prevSumpHeight;
    chinampaData.minimumSumpTroughLevel = prevSumpMin;
    chinampaData.maximumSumpTroughLevel = prevSumpMax;
    chinampaData.secondsSinceLastSumpTroughData = prevSumpSeconds;
    gotData = false;
    sumpRejected = true;  // the Sump answered - not a pull failure
  } else if (gotData && chinampaData.sumpTroughMeasuredHeight < 0) {
    chinampaData.sumpTroughMeasuredHeight = 0;  // -99 = no reading -> alert 8
  }
  if(gotData){
    leds[4] = CRGB(0, 255, 255);
    FastLED.show();
    if (sumpPullFailStreak >= SUMP_PULL_FAIL_LOG) eventLog("sump pull ok again after " + String(sumpPullFailStreak) + " failures");
    sumpPullFailStreak = 0;
  } else if (!sumpRejected && WiFi.status() == WL_CONNECTED) {
    // WiFi is up but the Sump did not answer (HTTP error or bad JSON) - a Sump-side problem
    sumpPullFailStreak++;
    if (sumpPullFailStreak == SUMP_PULL_FAIL_LOG) eventLog("sump pull failing with WiFi connected (" + String(SUMP_PULL_FAIL_LOG) + " in a row)");
  }
   Serial.println("gotData=" + String(gotData));
  // Serial.println("minimumFishTankHeight=" + String(chinampaData.minimumFishTankHeight));
  boolean keepgoing = true;
  chinampaData.alertstatus = false;
  chinampaData.alertcode = 0;
  boolean sendAMessage=false;
  if (chinampaData.secondsSinceLastSumpTroughData <= chinampaData.sumpTroughStaleDataSeconds && chinampaData.secondsSinceLastFishTankData <= chinampaData.fishTankStaleDataSeconds) {
    leds[5] = CRGB(0, 0, 0);
    chinampaData.alertstatus = false;
    chinampaData.alertcode = 99;
    FastLED.show();
  }

  if (chinampaData.secondsSinceLastFishTankData > chinampaData.fishTankStaleDataSeconds) {
    digitalWrite(PUMP_RELAY_PIN, LOW);
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;
    leds[3] = CRGB(255, 0, 0);
    leds[5] = CRGB(255, 0, 0);
    leds[6] = CRGB(255, 0, 0);
    leds[7] = CRGB(255, 0, 0);
    Serial.println("Going red because fish data is stale,chinampaData.secondsSinceLastFishTankData=" + String(chinampaData.secondsSinceLastFishTankData));
    keepgoing = false;
    FastLED.show();
    chinampaData.alertstatus = true;
    chinampaData.alertcode = 1;
  }


  if (chinampaData.secondsSinceLastSumpTroughData > chinampaData.sumpTroughStaleDataSeconds) {
    digitalWrite(PUMP_RELAY_PIN, LOW);
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;
    leds[4] = CRGB(255, 0, 0);
    leds[5] = CRGB(255, 0, 0);
    leds[6] = CRGB(255, 0, 0);
    leds[7] = CRGB(255, 0, 0);
    Serial.println("Going red because chinampaData.secondsSinceLastSumpTroughData data is stale,chinampaData.secondsSinceLastSumpTroughData=" + String(chinampaData.secondsSinceLastSumpTroughData));
    keepgoing = false;
    FastLED.show();
    chinampaData.alertstatus = true;
    chinampaData.alertcode = 2;
  }

  if (chinampaData.secondsSinceLastFishTankData > chinampaData.fishTankStaleDataSeconds && chinampaData.secondsSinceLastSumpTroughData > chinampaData.sumpTroughStaleDataSeconds) {
    chinampaData.alertstatus = true;
    chinampaData.alertcode = 3;
  }
  if (keepgoing) {
    leds[3] = CRGB(0, 255, 0);
    //  leds[5] = CRGB(0, 255, 0);
    if (chinampaData.fishTankMeasuredHeight >= (chinampaData.fishTankHeight - chinampaData.minimumFishTankLevel)) {
      //
      // close the fish tank solenoid
      //

      digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
      if (chinampaData.fishtankoutflowsolenoidrelaystatus){
        sendAMessage=true;
      }
      chinampaData.fishtankoutflowsolenoidrelaystatus = false;
      leds[7] = CRGB(0, 0, 0);
       
      //
      // now check the pump
      //
      if (chinampaData.secondsSinceLastSumpTroughData > chinampaData.sumpTroughStaleDataSeconds) {
        digitalWrite(PUMP_RELAY_PIN, LOW);
        leds[6] = CRGB(255, 0, 0);
        if (chinampaData.pumprelaystatus){
          // because the pump is on but we
          // are about to turn it off sendMessage
          sendAMessage=true;
        }
        chinampaData.pumprelaystatus = false;
      } else {
        if (chinampaData.sumpTroughMeasuredHeight >= (chinampaData.sumpTroughHeight - chinampaData.minimumSumpTroughLevel)) {
          digitalWrite(PUMP_RELAY_PIN, LOW);
          leds[6] = CRGB(255, 0, 255);
          chinampaData.alertstatus = true;
          chinampaData.alertcode = 5;
          if (chinampaData.pumprelaystatus){
            // because the pump is on but we
            // are about to turn it off sendMessage
            sendAMessage=true;
          }
          chinampaData.pumprelaystatus = false;

        } else {
          if (!chinampaData.pumprelaystatus){
            // because the pump is off but we
            // are about to turn it on sendMessage
            sendAMessage=true;
          }
          digitalWrite(PUMP_RELAY_PIN, HIGH);
          chinampaData.pumprelaystatus = true;
          leds[6] = CRGB(0, 255, 0);
        }

        Serial.println("line 328 1");
        keepgoing = false;
      }
      FastLED.show();
    }
   
  }

  // 2026-12-12: "full" is decided on the estimate (the last reading minus what the pump has typically added since -
  // see fishLevelEstimateCm), and a reading exactly at the maximum is full (12 Dec 09:39: 15.0 kept the pump on)
  float fishFullLine = chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel;
  float fishCtl = fishLevelEstimateCm();
  {
    static bool estimateStopped = false;
    bool byEstimate = chinampaData.fishTankMeasuredHeight > fishFullLine && fishCtl <= fishFullLine;
    if (byEstimate && !estimateStopped && chinampaData.pumprelaystatus) {
      fishPumpStopEvents++;
      eventLog("pump stopped on the estimate: last reading " + String(chinampaData.fishTankMeasuredHeight, 1) + " cm, pump on " +
               String(pumpOnMsSinceFish / 1000UL) + " s since -> about " + String(fishCtl, 1) + " cm (full at " + String(fishFullLine, 1) + ")");
    }
    estimateStopped = byEstimate;
  }
  if (keepgoing) {
    if (chinampaData.fishTankMeasuredHeight < (chinampaData.fishTankHeight - chinampaData.minimumFishTankLevel) && fishCtl > fishFullLine) {

      //
      // everything active
      //

      digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, HIGH);
      chinampaData.fishtankoutflowsolenoidrelaystatus = true;
      leds[7] = CRGB(0, 255, 0);
      Serial.println("line 502  fisdh tank is green");
      //
      // now check the pump
      //
      if (chinampaData.secondsSinceLastSumpTroughData > chinampaData.sumpTroughStaleDataSeconds) {
        if (chinampaData.pumprelaystatus){
            // because the pump is on but we
            // are about to turn it off sendMessage
            sendAMessage=true;
        }
        digitalWrite(PUMP_RELAY_PIN, LOW);
        chinampaData.pumprelaystatus = false;
        Serial.println("line 508  sump stale");
        leds[6] = CRGB(255, 0, 0);
      } else {
        if (chinampaData.sumpTroughMeasuredHeight >= (chinampaData.sumpTroughHeight - chinampaData.minimumSumpTroughLevel)) {
          if (chinampaData.pumprelaystatus){
            // because the pump is on but we
            // are about to turn it off sendMessage
            sendAMessage=true;
          }
          digitalWrite(PUMP_RELAY_PIN, LOW);
          chinampaData.pumprelaystatus = false;
          Serial.println("line 513  sump too low pump off");
          leds[6] = CRGB(0, 0, 0);
          leds[6] = CRGB(255, 0, 255);
          chinampaData.alertstatus = true;
          chinampaData.alertcode = 5;
        } else {
          if (!chinampaData.pumprelaystatus){
            // because the pump is off but we
            // are about to turn it on sendMessage
            sendAMessage=true;
          }
          digitalWrite(PUMP_RELAY_PIN, HIGH);
          chinampaData.pumprelaystatus = true;
          Serial.println("line 513  sump above min pump on");
          leds[6] = CRGB(0, 255, 0);
        }
      }
      
      keepgoing = false;
      FastLED.show();
    }
  }

  if (keepgoing) {
    if (fishCtl <= fishFullLine) {
      //
      // open the fish tankflow
      //
      Serial.println("line 529, fish tank too high");
      digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, HIGH);
      if (!chinampaData.fishtankoutflowsolenoidrelaystatus){
        // because the solenoid is off but we
        // are about to turn it on sendMessage
        sendAMessage=true;
      }
      chinampaData.fishtankoutflowsolenoidrelaystatus = true;
      leds[7] = CRGB(0, 0, 255);

      // the fish tank is too high, turn the pump off
      //
      digitalWrite(PUMP_RELAY_PIN, LOW);
      chinampaData.pumprelaystatus = false;
      leds[6] = CRGB(255, 255, 0);
      FastLED.show();
      Serial.println("line 468");
      keepgoing = false;
    }
  }

  // ---- Sump above its maximum: close the fish tank outflow solenoid (2026-11-12) ----
  // The night of 2026-11-11 the sump pond overflowed: the solenoid stayed open, and the only check on it
  // (outflow flow < 2 L/min, alert 4) relies on a flow meter that does not read reliably, and only lights
  // LEDs. So whatever the fish tank level says, the solenoid is not allowed to keep feeding a sump that
  // is already above its maximum. Same convention as the other levels: measuredHeight is the distance
  // from the sensor to the water, so water above the maximum means measured < height - maximum. Only
  // with fresh sump data and a real reading (0 = no reading, handled by alert 8 below). The pump is left
  // as the branches above set it - running it moves sump water up into the fish tank.
  static bool sumpOverMaxLogged = false;
  // 2026-11-23: the limit is sumpCeilingCm() (learned, see "Learned limits"), and once
  // hit it holds until the sump is 2 x its learned noise below it again, so the solenoid doesn't chatter.
  float sumpCeiling = sumpCeilingCm();
  if (chinampaData.secondsSinceLastSumpTroughData <= chinampaData.sumpTroughStaleDataSeconds &&
      chinampaData.sumpTroughMeasuredHeight > 0 &&
      chinampaData.sumpTroughMeasuredHeight < sumpCeiling + (sumpOverMaxLogged ? 2 * sumpNoiseCm() : 0.001f)) {
    // the solenoid is held closed at once; the pump kicks in on short sump rises, so alert 10 is reported (and
    // reaches the Emergency Channel) only once the hold has lasted a follow window
    static uint32_t holdStartMs = 0;
    if (!sumpOverMaxLogged) holdStartMs = millis();
    bool holdReported = millis() - holdStartMs >= followWindowSeconds() * 1000UL;
    static bool holdWasReported = false;
    if (holdReported && !holdWasReported) sendAMessage = true;
    holdWasReported = holdReported;
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;
    leds[5] = CRGB(255, 0, 0);
    leds[7] = CRGB(255, 0, 255);
    chinampaData.alertstatus = true;
    chinampaData.alertcode = holdReported ? ALERT_SUMP_HIGH : ALERT_SUMP_HIGH_HOLDING;
    Serial.println("sump above maximum, fish solenoid closed, sumpTroughMeasuredHeight=" + String(chinampaData.sumpTroughMeasuredHeight));
    if (!sumpOverMaxLogged) {
      eventLog("sump above maximum (measured=" + String(chinampaData.sumpTroughMeasuredHeight) + " ceiling=" + String(sumpCeiling) +
               " height=" + String(chinampaData.sumpTroughHeight) + " max=" + String(chinampaData.maximumSumpTroughLevel) + "), fish solenoid closed");
      sumpOverMaxLogged = true;
    }
    FastLED.show();
  } else if (sumpOverMaxLogged) {
    eventLog("sump back below maximum, fish solenoid control resumed");
    sumpOverMaxLogged = false;
  }

// Alerts 6-9 send a record when they START (2026-12-02). Before, each block sent when "alertcode != 6/7/8/9" - but
// alertcode is reset to 0/99 at the top of every cycle, so that was always true: in these alerts Chinampa sent its
// 248-byte record (~1.2 s on air) every 5 s, and was deaf to FISHTANK's packets a quarter of the time or more -
// 2 Dec 09:00-11:00 (alert 6) fish data went stale (alert 1) again and again. Now each remembers whether it was
// on in the previous cycle.
static bool lowWaterWas = false, fishNoReadingWas = false, sumpNoReadingWas = false, bothNoReadingWas = false;
bool lowWaterNow = chinampaData.secondsSinceLastFishTankData < chinampaData.fishTankStaleDataSeconds &&
    chinampaData.secondsSinceLastSumpTroughData < chinampaData.sumpTroughStaleDataSeconds &&
    chinampaData.sumpTroughMeasuredHeight >= (chinampaData.sumpTroughHeight - chinampaData.minimumSumpTroughLevel) &&
    chinampaData.fishTankMeasuredHeight >= (chinampaData.fishTankHeight - chinampaData.minimumFishTankLevel);
bool fishNoReadingNow = chinampaData.fishTankMeasuredHeight == 0;
bool sumpNoReadingNow = chinampaData.sumpTroughMeasuredHeight == 0;
bool bothNoReadingNow = fishNoReadingNow && sumpNoReadingNow;

if (lowWaterNow) {
    if (!lowWaterWas) sendAMessage = true;   // the system just found there is not enough water
      chinampaData.alertstatus = true;
      chinampaData.alertcode = 6;
      leds[5] = CRGB(255, 0, 255);
      leds[6] = CRGB(255, 0, 255);
      leds[7] = CRGB(255, 0, 255);

}

if (fishNoReadingNow) {
   if (!fishNoReadingWas) sendAMessage = true;
   chinampaData.alertstatus = true;
    chinampaData.alertcode = 7;
    leds[5] = CRGB(255, 0, 255);
    leds[6] = CRGB(255, 0, 255);
    leds[7] = CRGB(255, 0, 255);
    digitalWrite(PUMP_RELAY_PIN, LOW);
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.pumprelaystatus = false;
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;
}

if (sumpNoReadingNow) {
   if (!sumpNoReadingWas) sendAMessage = true;
   chinampaData.alertstatus = true;
      chinampaData.alertcode = 8;
      leds[5] = CRGB(255, 0, 255);
      leds[6] = CRGB(255, 0, 255);
      leds[7] = CRGB(255, 0, 255);
    digitalWrite(PUMP_RELAY_PIN, LOW);
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.pumprelaystatus = false;
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;


}

if (bothNoReadingNow) {
    if (!bothNoReadingWas) sendAMessage = true;
   chinampaData.alertstatus = true;
   
      chinampaData.alertcode = 9;
      leds[5] = CRGB(255, 0, 255);
      leds[6] = CRGB(255, 0, 255);
      leds[7] = CRGB(255, 0, 255);
    digitalWrite(PUMP_RELAY_PIN, LOW);
    digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    chinampaData.pumprelaystatus = false;
    chinampaData.fishtankoutflowsolenoidrelaystatus = false;


}
// and once when one ends, so Annabelle sees it end
if ((lowWaterWas && !lowWaterNow) || (fishNoReadingWas && !fishNoReadingNow) ||
    (sumpNoReadingWas && !sumpNoReadingNow) || (bothNoReadingWas && !bothNoReadingNow)) sendAMessage = true;
lowWaterWas = lowWaterNow;
fishNoReadingWas = fishNoReadingNow;
sumpNoReadingWas = sumpNoReadingNow;
bothNoReadingWas = bothNoReadingNow;

  // ---- Fish sensor fault (2026-12-02, see "Fish sensor plausibility"): solenoid closed, pump off ----
  {
    static uint8_t lastFishFaultCode = 0;
    static uint32_t lastFishFaultSendMs = 0;
    uint8_t code = 0;
    if (fishFault && chinampaData.secondsSinceLastFishTankData <= chinampaData.fishTankStaleDataSeconds) {
      code = millis() - fishFaultSinceMs >= followWindowSeconds() * 1000UL ? ALERT_FISH_SENSOR_FAULT : ALERT_FISH_SENSOR_SUSPECT;
      digitalWrite(PUMP_RELAY_PIN, LOW);
      chinampaData.pumprelaystatus = false;
      // drain check (2026-12-12): the solenoid is left as the branches above set it (open for an over-full reading,
      // closed by the sump ceiling hold) until it ends; then it closes
      static bool drainCheckWasOpen = false;
      bool drainCheck = fishDrainCheckOpen();
      if (!drainCheck) {
        digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
        chinampaData.fishtankoutflowsolenoidrelaystatus = false;
        if (drainCheckWasOpen) eventLog("drain check over: the fish reading stayed over-full (" + String(fishSuspectReading, 1) + " cm) - solenoid closed");
      }
      drainCheckWasOpen = drainCheck;
      chinampaData.alertstatus = true;
      chinampaData.alertcode = code;
      leds[3] = CRGB(255, 0, 255);
      leds[5] = CRGB(255, 0, 0);
      leds[6] = CRGB(255, 0, 0);
      leds[7] = CRGB(255, 0, 255);
      FastLED.show();
      // on every change, and every 5 min so a lost LoRa packet cannot hide it from Annabelle
      if (code != lastFishFaultCode || millis() - lastFishFaultSendMs > 300000UL) {
        lastFishFaultSendMs = millis();
        sendAMessage = true;
      }
    } else {
      if (lastFishFaultCode != 0) sendAMessage = true;  // Annabelle sees it end ("OK again")
      // a reading not believed yet (before the fault): the pump stays off, so the next reading is still judged
      // with the pump off - a pump burst would otherwise let the stuck reading in as "trusted"
      if (fishSuspectSinceMs != 0) {
        digitalWrite(PUMP_RELAY_PIN, LOW);
        chinampaData.pumprelaystatus = false;
      }
    }
    lastFishFaultCode = code;
  }
  if (chinampaData.pumprelaystatus) fishEmptiestSincePumpOff = 0;   // rule C: "since the pump stopped" starts again
  if (chinampaData.pumprelaystatus) lastPumpOnMs = millis();
  // pump-on time since the trusted / last fish reading (see fishLevelEstimateCm and the plausibility rules): the
  // pump state set in the previous cycle ran for the time since it
  {
    static uint32_t prevCycleMs = 0;
    static bool prevPumpOn = false;
    uint32_t nowMs = millis();
    if (prevCycleMs != 0 && prevPumpOn) {
      uint32_t dt = nowMs - prevCycleMs;
      pumpOnMsSinceTrusted += dt;
      pumpOnMsSinceFish += dt;
    }
    prevCycleMs = nowMs;
    prevPumpOn = chinampaData.pumprelaystatus;
  }

  // ---- System pause: the fish tank must follow the actuators, and a drain opening has a time budget ----
  // (2026-11-23, limits from "Learned limits"). Runs after every branch above has set the relays for this cycle.
  {
    static uint8_t mode = 0;                 // 0 none, 1 draining (solenoid open, pump off), 2 filling (pump on, solenoid closed)
    static uint32_t modeLastSeenMs = 0, followStartMs = 0;
    static float followRef = 0;              // drain: lowest reading since the window began; fill: highest
    static bool opening = false;             // the solenoid is open (gaps under a minute don't end an opening)
    static uint32_t solLastOpenMs = 0, drainMs = 0, lastTickMs = 0, releaseSinceMs = 0;
    uint32_t nowMs = millis();
    uint32_t dt = lastTickMs ? nowMs - lastTickMs : 0;
    lastTickMs = nowMs;
    float fish = chinampaData.fishTankMeasuredHeight;
    bool fishFresh = fish > 0 && chinampaData.secondsSinceLastFishTankData <= chinampaData.fishTankStaleDataSeconds;
    bool sumpFresh = chinampaData.sumpTroughMeasuredHeight > 0 && chinampaData.secondsSinceLastSumpTroughData <= chinampaData.sumpTroughStaleDataSeconds;

    // A pause from 11/13 ends by itself when, for 2 minutes, the fish reading is away from where it stuck and both
    // tanks have fresh data; after 11 the reading must also not say "too full" (with the solenoid and pump off the
    // tank cannot have filled - on 21 Nov the stuck sensor hopped between 12.5 and 9.9, both "too full").
    if (pauseCode == ALERT_PAUSE_FISH_NOT_DRAINING || pauseCode == ALERT_PAUSE_FISH_NOT_FILLING) {
      bool ok = fishFresh && sumpFresh && fabs(fish - pauseFish) >= pauseReleaseCm() &&
                (pauseCode != ALERT_PAUSE_FISH_NOT_DRAINING || fish >= chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel);
      if (!ok) {
        releaseSinceMs = 0;
      } else {
        if (releaseSinceMs == 0) releaseSinceMs = nowMs;
        uint8_t recent = 0;
        for (int i = 0; i < PAUSE_AUTO_RELEASE_MAX; i++) if (pauseTimesMs[i] != 0 && nowMs - pauseTimesMs[i] < 86400000UL) recent++;
        if (nowMs - releaseSinceMs >= 120000UL && recent < PAUSE_AUTO_RELEASE_MAX) {
          eventLog("system pause " + String(pauseCode) + " ended: fish reading " + String(pauseFish) + " -> " + String(fish));
          pauseCode = 0;
          savePause();
          sendAMessage = true;
          mode = 0;
          opening = false;
          releaseSinceMs = 0;
        }
      }
    }

    if (pauseCode == 0) {
      bool sol = chinampaData.fishtankoutflowsolenoidrelaystatus, pump = chinampaData.pumprelaystatus;

      // water budget: time spent draining a fish tank that reads OVER-FULL (solenoid open, pump off, reading above
      // the maximum), per opening. Not all pump-off time: in normal circulation the solenoid stays open as long as
      // the fish tank is in its band - 90 min and more (23 Nov 09:55-11:26 tripped a cap that counted it all).
      // An over-full tank drains back to its maximum in minutes; a sensor stuck at "too full" never does.
      bool overfull = fishFresh && fish < chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel;
      if (sol) {
        if (!opening || nowMs - solLastOpenMs > 60000UL) {
          opening = true;
          drainMs = 0;
          dt = 0;
        }
        solLastOpenMs = nowMs;
        if (!pump && overfull) drainMs += dt;
      } else if (opening && nowMs - solLastOpenMs > 60000UL) {
        opening = false;
        learnOpening(drainMs);               // ended normally: its length teaches the water budget
      }
      if (sol || pump) relayActiveMs = nowMs;
      static uint32_t lastSumpLearnMs = 0;
      if (sumpFresh && nowMs - lastSumpLearnMs >= 60000UL) {
        lastSumpLearnMs = nowMs;
        learnSumpMinute(chinampaData.sumpTroughMeasuredHeight, sol && !pump);
      }
      static uint32_t lastLearnSaveMs = 0;
      if (learnedDirty && nowMs - lastLearnSaveMs >= 600000UL) {
        lastLearnSaveMs = nowMs;
        saveLearned();
      }

      // follow check. The pump comes on for seconds at a time while the sump sits at its minimum, pushing the
      // fish tank back up during a drain (19-20 Nov), so solenoid AND pump on ends the window - neither
      // direction can be judged then.
      uint8_t now = (sol && !pump) ? 1 : (pump && !sol) ? 2 : (sol && pump) ? 3 : 0;
      if (now == 1 || now == 2) {
        if (now != mode || nowMs - modeLastSeenMs > 60000UL) {
          mode = now;
          followStartMs = nowMs;
          followRef = fish;
        }
        modeLastSeenMs = nowMs;
      } else if (now == 3 || nowMs - modeLastSeenMs > 60000UL) {
        mode = 0;
      }

      uint8_t trip = 0;
      if (mode != 0 && now == mode) {
        // no reading to judge: stale/0 is handled by alerts 1/7, and a reading not believed by the fish sensor
        // plausibility rules (alerts 17/16, incl. the drain check, 2026-12-12) is judged there, not here
        if (!fishFresh || fishSuspectSinceMs != 0) {
          followStartMs = nowMs;
          followRef = fish;
        } else {
          if (followRef <= 0) followRef = fish;
          // against the lowest (drain) / highest (fill) reading so far: the readings jump +-2-3 cm
          if (mode == 1 && fish < followRef) followRef = fish;
          if (mode == 2 && fish > followRef) followRef = fish;
          float moved = (mode == 1) ? fish - followRef : followRef - fish;
          if (moved >= followMinCm()) {
            if (mode == 1) { learnFollowGap(nowMs - followStartMs); lastFollowProgressMs = nowMs; }
            followStartMs = nowMs;           // following: a new window from here
            followRef = fish;
          } else if (nowMs - followStartMs >= followWindowSeconds() * 1000UL) {
            trip = (mode == 1) ? ALERT_PAUSE_FISH_NOT_DRAINING : ALERT_PAUSE_FISH_NOT_FILLING;
          }
        }
      }
      if (!trip && opening && drainMs >= maxDrainSeconds() * 1000UL) trip = ALERT_PAUSE_SOLENOID_TOO_LONG;
      if (trip) {
        pauseCode = trip;
        pauseFish = fish;
        for (int i = PAUSE_AUTO_RELEASE_MAX - 1; i > 0; i--) pauseTimesMs[i] = pauseTimesMs[i - 1];
        pauseTimesMs[0] = nowMs;
        savePause();
        sendAMessage = true;
        mode = 0;
        opening = false;
        releaseSinceMs = 0;
        eventLog("SYSTEM PAUSE " + String(trip) + ": " + String(pauseReason(trip)) + " (fish " + String(fish) + ", drain " +
                 String(drainMs / 60000UL) + " min, sump " + String(chinampaData.sumpTroughMeasuredHeight) + ") - solenoid closed, pump off");
      }
    }

    if (pauseCode != 0) {
      digitalWrite(PUMP_RELAY_PIN, LOW);
      digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
      chinampaData.pumprelaystatus = false;
      chinampaData.fishtankoutflowsolenoidrelaystatus = false;
      chinampaData.alertstatus = true;
      chinampaData.alertcode = pauseCode;
      leds[3] = CRGB(255, 0, 255);
      leds[5] = CRGB(255, 0, 0);
      leds[6] = CRGB(255, 0, 0);
      leds[7] = CRGB(255, 0, 255);
      FastLED.show();
      // repeat the paused record every 5 min, so a lost LoRa packet cannot hide the pause from Annabelle
      static uint32_t lastPauseSendMs = 0;
      if (nowMs - lastPauseSendMs > 300000UL) {
        lastPauseSendMs = nowMs;
        sendAMessage = true;
      }
    }
  }

  // ---- Test alert (code 14): only the reported code, the pump and solenoid are untouched ----
  if (testAlertUntilMs != 0) {
    if ((int32_t)(millis() - testAlertUntilMs) >= 0) {
      testAlertUntilMs = 0;
      eventLog("test alert over");
      sendAMessage = true;                   // Annabelle sees it end ("OK again")
    } else if (pauseCode == 0) {
      chinampaData.alertstatus = true;
      chinampaData.alertcode = CHINAMPA_ALERT_TEST;
      static uint32_t lastTestSendMs = 0;
      if (millis() - lastTestSendMs > 60000UL) { lastTestSendMs = millis(); sendAMessage = true; }
    }
  }

  //
  // read the fish tank outflow flow
  //
  unsigned long currentTime = millis();
  unsigned long timeElapsed = currentTime - lastFlowReadTime;

  // Disable interrupt while reading
  detachInterrupt(digitalPinToInterrupt(FISH_TANK_OUTFLOW_FLOW_METER));

  // Store pulse count and reset
  int currentPulseCount = flowMeterPulseCount;
  flowMeterPulseCount = 0;

  // Re-enable interrupt
  attachInterrupt(digitalPinToInterrupt(FISH_TANK_OUTFLOW_FLOW_METER), fishTankOutflowPulseCounter, RISING);
  // Calculate flow rate in L/min
  // (pulses / calibration factor) = liters
  // (liters / seconds) * 60 = L/min
  float pulsesPerLitre = chinampaData.fishtankoutQFactor > 0 ? chinampaData.fishtankoutQFactor : 63.0f;
  float litersFlowed = currentPulseCount / pulsesPerLitre;
  chinampaData.fishtankoutflowflowRate = (litersFlowed / (timeElapsed / 1000.0)) * 60.0;
  Serial.println("line 596,litersFlowed=" + String(litersFlowed) + "  currentPulseCount=" + String(currentPulseCount) + " timeElapsed=" + String(timeElapsed));

  // Add to total volume
  fishTankTotalOutflow += litersFlowed;

  // Update last read time
  lastFlowReadTime = currentTime;

  chinampaData.fishtankoutPulsePerMinute = 60 * (currentPulseCount / (timeElapsed / 1000.0));


  if (digitalRead(FISH_OUTPUT_SOLENOID_RELAY) && chinampaData.fishtankoutflowflowRate < 2) {
    //digitalWrite(PUMP_RELAY_PIN, LOW);
    //  digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
    leds[3] = CRGB(255, 0, 0);
    leds[5] = CRGB(255, 0, 0);
    leds[6] = CRGB(255, 0, 0);
    leds[7] = CRGB(255, 0, 0);
    Serial.println("Going red because fish solenouid is open and the fish opuitflow flow is less less than 2, flow=" + String(chinampaData.fishtankoutflowflowRate));
    FastLED.show();
    chinampaData.alertstatus = true;
    chinampaData.alertcode = 4;
  }

  microTempSensor.requestTemperatures();  // Send the command to get temperatures
  chinampaData.microtemperature = microTempSensor.getTempCByIndex(0);
  //Serial.println(" Micro T:" + String(chinampaData.microtemperature) );
  if (chinampaData.microtemperature > chinampaData.microtemperatureMaximum) {
    chinampaData.sensorstatus[0] = true;
  } else {
    chinampaData.sensorstatus[0] = false;
  }

  //
  // RTC_BATT_VOLT Voltage
  //

  float total = 0;
  uint8_t samples = 10;
  for (int x = 0; x < samples; x++) {           // multiple analogue readings for averaging
    total = total + analogRead(RTC_BATT_VOLT);  // add each value to a total
    delay(1);
  }
  float average = total / samples;
  float voltage = (average / 4095.0) * Vref;
  // Calculate the actual voltage using the voltage divider formula
  // float rtcBatVoltage = (voltage * (R1 + R2)) / R2;
  chinampaData.rtcBatVolt = (voltage * (R1 + R2)) / R2;

  chinampaData.rssi = 0;
  chinampaData.snr = 0;
  ////wifiManager.setSensorString(sensorData);
  cleareddisplay1 = true;

 if (sendAMessage) {
    sendMessage();
 }
}

void restartWifi() {
  //FastLED.setBrightness(50);
  for (int i = 0; i < NUM_LEDS; i++) {
    leds[i] = CRGB(0, 0, 0);
  }
  leds[1] = CRGB(255, 0, 255);
  leds[2] = CRGB(255, 0, 255);
  leds[3] = CRGB(255, 0, 255);
  leds[5] = CRGB(255, 0, 255);
  // (2026-12-01: leds[9], [11], [12], [13] removed - NUM_LEDS is 8, they wrote past the end of the array)
  FastLED.show();
  if (!initiatedWifi) {

    leds[7] = CRGB(255, 0, 255);
    FastLED.show();
    // Serial.print(F("Before Starting Wifi cap="));
    // Serial.println(digitalStablesData.capacitorVoltage);
    addWebPageRoutes();
    wifiManager.start();
    initiatedWifi = true;
  }
  Serial.println("Starting wifi");

  wifiManager.restartWifi();

  bool stationmode = wifiManager.getStationMode();
  chinampaData.internetAvailable = wifiManager.getInternetAvailable();
  //     digitalWrite(WATCHDOG_WDI, HIGH);
  //    delay(2);
  //    digitalWrite(WATCHDOG_WDI, LOW);
  Serial.print("Starting wifi stationmode=");
  // Serial.println(stationmode);
  // Serial.print("digitalStablesData.internetAvailable=");
  // Serial.println(digitalStablesData.internetAvailable);

  //  serialNumber = //wifiManager.getMacAddress();
  wifiManager.setSerialNumber(serialNumber);
  wifiManager.setLora(loraActive);
  String ssid = wifiManager.getSSID();
  String ipAddress = "";
  uint8_t ipi;
  if (stationmode) {
    ipAddress = wifiManager.getIpAddress();
      Serial.print("ipaddress=");
     Serial.println(ipAddress);

    if (ipAddress == "" || ipAddress == "0.0.0.0") {

      setApMode();
    } else {
      setStationMode(ipAddress);
    }
  } else {
    setApMode();
  }
  //    digitalWrite(WATCHDOG_WDI, HIGH);
  //    delay(2);
  //    digitalWrite(WATCHDOG_WDI, LOW);

  chinampaData.loraActive = loraActive;
  uint8_t ipl = ipAddress.length() + 1;
  char ipa[ipl];
  ipAddress.toCharArray(ipa, ipl);
  for (int i = 0; i < NUM_LEDS; i++) {
    leds[i] = CRGB(0, 0, 0);
  }
  FastLED.show();
  // Serial.println("in ino Done starting wifi");
}




// XOR over every byte except the checksum itself - same scheme as the other LoRa records.
uint8_t vitalSignsChecksum(const VitalSignsRecord &r) {
  const uint8_t *p = (const uint8_t *)&r;
  size_t offset = offsetof(VitalSignsRecord, checksum);
  uint8_t checksum = 0;
  for (size_t i = 0; i < sizeof(VitalSignsRecord); i++) {
    if (i != offset) checksum ^= p[i];
  }
  return checksum;
}

// Sends the VitalSignsRecord VITAL_SIGNS_GAP_MS after the data packet (Annabelle has one LoRa FIFO).
void sendVitalSigns() {
  VitalSignsRecord record = vitalSigns.buildRecord(chinampaData.serialnumberarray, FIRMWARE_BUILD, wifiStatusMask());
  wifiDroppedSinceVitals = false;
  record.totpcode = secretManager.generateCode();
  record.checksum = vitalSignsChecksum(record);
  delay(VITAL_SIGNS_GAP_MS);
  LoRa_txMode();
  bool sent = false;
  for (int retries = 0; retries < MAX_RETRIES && !sent; retries++) {
    cadResult = performCAD();
    if (cadResult == LORA_OK) {
      LoRa.beginPacket();
      LoRa.write((uint8_t *)&record, sizeof(record));
      sent = LoRa.endPacket(false);
      loraDio0Fired = false;  // TX done, not a packet
      break;
    } else if (cadResult == LORA_CHANNEL_BUSY) {
      linkHealth.noteBusy(avgRssi);
      delay(random(MIN_BACKOFF, MAX_BACKOFF));
    } else {
      break;
    }
  }
  LoRa_rxMode();
  if (sent) vitalSigns.markSent();
  lastVitalSignsMs = millis();
  // The LinkHealthRecord follows, sent from loop() once Annabelle has had time to read this one.
  linkHealthPending = true;
  linkHealthDueMs = millis() + LINK_HEALTH_GAP_MS;
}

void eventLog(const String &msg) {
  char ts[24];
  snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d ", currentTimerRecord.year, currentTimerRecord.month,
           currentTimerRecord.date, currentTimerRecord.hour, currentTimerRecord.minute, currentTimerRecord.second);
  Serial.print("EventLog ");
  Serial.print(ts);
  Serial.println(msg);
  if (!fsMounted) return;
  File f = LittleFS.open(EVENT_LOG_FILE, "a");
  if (!f) return;
  if (f.size() > EVENT_LOG_MAX_BYTES) {
    f.close();
    LittleFS.remove(EVENT_LOG_OLD_FILE);
    LittleFS.rename(EVENT_LOG_FILE, EVENT_LOG_OLD_FILE);
    f = LittleFS.open(EVENT_LOG_FILE, "a");
    if (!f) return;
  }
  f.print(ts);
  f.println(msg);
  f.close();
}

void printEventLog() {
  Serial.print("LastCrash=");
  Serial.println(lastCrash.length() ? lastCrash : "none");
  Serial.println("WifiDrops=" + String(wifiDropCount) + " WifiReconnects=" + String(wifiReconnectCount) +
                 " WifiDownSeconds=" + String(wifiDownSeconds) + " WifiMask=" + String(wifiStatusMask()));
  const char *files[] = { EVENT_LOG_OLD_FILE, EVENT_LOG_FILE };
  for (const char *name : files) {
    File in = fsMounted ? LittleFS.open(name, "r") : File();
    if (!in) continue;
    while (in.available()) Serial.write(in.read());
    in.close();
  }
}

const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

const char *wifiReasonName(uint8_t reason) {
  switch (reason) {
    case 2: return "AUTH_EXPIRE";
    case 4: return "ASSOC_EXPIRE";
    case 8: return "ASSOC_LEAVE";
    case 15: return "4WAY_HANDSHAKE_TIMEOUT";
    case 200: return "BEACON_TIMEOUT";
    case 201: return "NO_AP_FOUND";
    case 202: return "AUTH_FAIL";
    case 203: return "ASSOC_FAIL";
    case 204: return "HANDSHAKE_TIMEOUT";
    case 205: return "CONNECTION_FAIL";
    default: return "";
  }
}

// Runs in the WiFi event task, not loop(): only record, checkWifi() does the logging.
void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    wifiLastDisconnectReason = info.wifi_sta_disconnected.reason;
    wifiDisconnectEvent = true;
  }
}

// Reported in the VitalSigns i2cDeviceMask field (device-specific bits):
// bit 0 = connected to the Sump WiFi now, bit 1 = in access-point mode (not even trying the Sump),
// bit 2 = the WiFi dropped at least once since the previous VitalSigns record,
// bit 3 = WiFi up but the Sump is not answering (SUMP_PULL_FAIL_LOG pulls in a row failed).
uint8_t wifiStatusMask() {
  uint8_t mask = 0;
  if (WiFi.status() == WL_CONNECTED) mask |= 0x01;
  if (!(WiFi.getMode() & WIFI_MODE_STA)) mask |= 0x02;
  if (wifiDroppedSinceVitals) mask |= 0x04;
  if (sumpPullFailStreak >= SUMP_PULL_FAIL_LOG) mask |= 0x08;
  return mask;
}

// Starts a connection to the Sump network without waiting (connectSTA() blocks for up to 21 s,
// too long to stop the pump/solenoid logic every couple of minutes). Also leaves the AP fallback.
void startWifiReconnect() {
  WiFi.disconnect(false);
  if (!(WiFi.getMode() & WIFI_MODE_STA)) WiFi.mode(WIFI_STA);
  WiFi.begin(secretManager.getSSID().c_str(), secretManager.getWifiPassword().c_str());
}

// Once a second from loop().
void checkWifi() {
  bool connected = WiFi.status() == WL_CONNECTED;
  if (wifiDisconnectEvent) {
    wifiDisconnectEvent = false;
    if (wifiWasConnected) {  // retries while already down also raise this event - log only the drop
      uint8_t reason = wifiLastDisconnectReason;
      eventLog("wifi dropped reason=" + String(reason) + " " + wifiReasonName(reason) + " lastRssi=" + String(wifiLastRssi));
    }
  }
  if (connected) {
    if (!wifiWasConnected) {
      if (wifiDownSeconds > 0) {
        wifiReconnectCount++;
        eventLog("wifi connected ip=" + WiFi.localIP().toString() + " after " + String(wifiDownSeconds) + " s down");
      } else {
        eventLog("wifi connected ip=" + WiFi.localIP().toString());
      }
    }
    wifiWasConnected = true;
    wifiDownSeconds = 0;
    wifiLastRssi = WiFi.RSSI();
    return;
  }
  if (wifiWasConnected) {
    wifiWasConnected = false;
    wifiDropCount++;
    wifiDroppedSinceVitals = true;
  }
  wifiDownSeconds++;
  if (wifiDownSeconds % WIFI_RETRY_SECONDS == 0) {
    bool apMode = !(WiFi.getMode() & WIFI_MODE_STA);
    eventLog(String("wifi down ") + wifiDownSeconds + " s" + (apMode ? " (AP mode)" : "") + ", reconnecting");
    startWifiReconnect();
  }
}

// Same capture as Annabelle: summary of the core dump of the last panic, one line, kept in
// LAST_CRASH_FILE and the event log. Decode with Projects/Annabelle/claude/decode_crash.sh (needs
// the .elf of the build that crashed - save it after every flash).
void recordCoreDump() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  String knownFingerprint = "";
  File f = LittleFS.open(LAST_CRASH_FILE, "r");
  if (f) {
    lastCrash = f.readStringUntil('\n');
    knownFingerprint = f.readStringUntil('\n');
    f.close();
    lastCrash.trim();
    knownFingerprint.trim();
  }
  if (esp_core_dump_image_check() != ESP_OK) return;  // no (valid) dump in flash

  esp_core_dump_summary_t *summary = (esp_core_dump_summary_t *)malloc(sizeof(esp_core_dump_summary_t));
  if (summary == nullptr) return;
  if (esp_core_dump_get_summary(summary) != ESP_OK) {
    free(summary);
    return;
  }
  size_t dumpAddr = 0, dumpSize = 0;
  esp_core_dump_image_get(&dumpAddr, &dumpSize);
  uint32_t fp = (uint32_t)dumpSize ^ summary->exc_pc ^ summary->exc_tcb;
  for (uint32_t i = 0; i < summary->exc_bt_info.depth && i < 16; i++) fp = fp * 31 + summary->exc_bt_info.bt[i];
  char fingerprint[12];
  snprintf(fingerprint, sizeof(fingerprint), "%08lx", (unsigned long)fp);
  if (knownFingerprint == fingerprint) {  // already recorded
    free(summary);
    return;
  }

  char reason[200] = "";
  if (esp_core_dump_get_panic_reason(reason, sizeof(reason)) != ESP_OK) strcpy(reason, "?");
  char buf[64];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d;", currentTimerRecord.year, currentTimerRecord.month,
           currentTimerRecord.date, currentTimerRecord.hour, currentTimerRecord.minute, currentTimerRecord.second);
  String line = String(buf) + reason + ";" + String(summary->exc_task) + ";";
  snprintf(buf, sizeof(buf), "0x%08lx;", (unsigned long)summary->exc_pc);
  line += buf;
  for (uint32_t i = 0; i < summary->exc_bt_info.depth && i < 16; i++) {
    snprintf(buf, sizeof(buf), "%s0x%08lx", i > 0 ? " " : "", (unsigned long)summary->exc_bt_info.bt[i]);
    line += buf;
  }
  if (summary->exc_bt_info.corrupted) line += " (corrupted)";
  line += ";";
  for (int i = 0; i < 8 && summary->app_elf_sha256[i]; i++) line += (char)summary->app_elf_sha256[i];
  const esp_core_dump_summary_extra_info_t &ex = summary->ex_info;
  snprintf(buf, sizeof(buf), ";cause=%lu vaddr=0x%08lx a0=0x%08lx", (unsigned long)ex.exc_cause,
           (unsigned long)ex.exc_vaddr, (unsigned long)((ex.exc_a[0] & 0x3FFFFFFFUL) | 0x40000000UL));
  line += buf;
  for (int i = 0; i < EPCx_REGISTER_COUNT; i++) {
    if (!(ex.epcx_reg_bits & (1 << i))) continue;
    snprintf(buf, sizeof(buf), " epc%d=0x%08lx", i + 1, (unsigned long)ex.epcx[i]);
    line += buf;
  }
  free(summary);
  line.replace("\n", " ");
  line.replace("\r", " ");
  lastCrash = line;

  File out = LittleFS.open(LAST_CRASH_FILE, "w");
  if (out) {
    out.println(lastCrash);
    out.println(fingerprint);
    out.close();
  }
  eventLog("crash " + lastCrash);
#endif
}

// ---- Chinampa's web page (2026-12-01, v7) ----
// A Daffodil-style page (settings cog, power, diagnostics, a pill per sensor) at http://<Chinampa's IP>/ on the
// Sump's WiFi, so a stuck system can be seen and its pause cleared from a phone - before, ClearPause needed the
// serial port or Paula over LoRa. The page is web/index.html, gzipped into WebPage.h by build_web.py (in flash,
// so any firmware flash brings it). Its routes are added before ChinampaWifiManager::start() adds its own, so
// "/" is this page; the old page is still at /index.html.
//   GET  /api/state   everything the page shows (JSON)
//   GET  /api/log     the end of the event log
//   POST /api/action  do=clearpause | testalert | setgps (lat, lon) | setqfactor (q)
// The web server runs in its own task: an action is only queued here and done by loop() (handleWebAction), so
// the pause, NVS and LoRa are only ever touched from loop().
#define WEB_ACTION_NONE 0
#define WEB_ACTION_CLEAR_PAUSE 1
#define WEB_ACTION_TEST_ALERT 2
#define WEB_ACTION_SET_GPS 3
#define WEB_ACTION_SET_QFACTOR 4
volatile uint8_t webAction = WEB_ACTION_NONE;
float webActionArg1 = 0, webActionArg2 = 0;
String webActionFrom = "";
bool webPageRoutesAdded = false;

void webStateJson(AsyncWebServerRequest *request) {
  JsonDocument j;
  char ts[24];
  snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d", currentTimerRecord.year, currentTimerRecord.month,
           currentTimerRecord.date, currentTimerRecord.hour, currentTimerRecord.minute, currentTimerRecord.second);
  char sn[17];
  for (int i = 0; i < 8; i++) snprintf(sn + 2 * i, 3, "%02X", chinampaData.serialnumberarray[i]);
  j["name"] = chinampaData.devicename;
  j["short"] = chinampaData.deviceshortname;
  j["serial"] = sn;
  j["fw"] = firmwareVersion;
  j["build"] = FIRMWARE_BUILD_TIME;
  j["time"] = ts;
  j["uptime"] = (uint32_t)(millis() / 1000UL);
  j["lat"] = chinampaData.latitude;
  j["lon"] = chinampaData.longitude;
  bool wifiUp = WiFi.status() == WL_CONNECTED;
  j["wifiUp"] = wifiUp;
  j["ssid"] = WiFi.SSID();
  j["rssi"] = wifiUp ? WiFi.RSSI() : 0;
  j["ip"] = wifiUp ? WiFi.localIP().toString() : String(chinampaData.ipAddress);
  j["lora"] = loraActive;
  j["alert"] = chinampaData.alertcode;
  j["pause"] = pauseCode;
  j["pauseReason"] = pauseReason(pauseCode);
  j["pauseFish"] = pauseFish;
  j["releaseCm"] = pauseReleaseCm();
  j["test"] = testAlertUntilMs ? (int32_t)(testAlertUntilMs - millis()) / 1000 : 0;
  // fish sensor plausibility (2026-12-02): 0 none, 1 readings ignored, 2 fault (alert 16/17)
  JsonObject fs = j["fishSensor"].to<JsonObject>();
  fs["state"] = fishFault ? 2 : (fishSuspectSinceMs ? 1 : 0);
  fs["reading"] = fishSuspectReading;
  fs["trusted"] = fishTrustedBaseline();
  fs["why"] = fishSuspectWhy;
  fs["secs"] = fishSuspectSinceMs ? (millis() - fishSuspectSinceMs) / 1000UL : 0;
  fs["limit"] = fishJumpLimitCm();
  fs["suspects"] = fishSuspectEvents;
  fs["faults"] = fishFaultEvents;
  JsonObject f = j["fish"].to<JsonObject>();
  f["d"] = chinampaData.fishTankMeasuredHeight;
  f["h"] = chinampaData.fishTankHeight;
  f["min"] = chinampaData.minimumFishTankLevel;
  f["max"] = chinampaData.maximumFishTankLevel;
  f["age"] = chinampaData.secondsSinceLastFishTankData;
  f["stale"] = chinampaData.fishTankStaleDataSeconds;
  JsonObject s = j["sump"].to<JsonObject>();
  s["d"] = chinampaData.sumpTroughMeasuredHeight;
  s["h"] = chinampaData.sumpTroughHeight;
  s["min"] = chinampaData.minimumSumpTroughLevel;
  s["max"] = chinampaData.maximumSumpTroughLevel;
  s["age"] = chinampaData.secondsSinceLastSumpTroughData;
  s["stale"] = chinampaData.sumpTroughStaleDataSeconds;
  j["pump"] = chinampaData.pumprelaystatus;
  j["sol"] = chinampaData.fishtankoutflowsolenoidrelaystatus;
  j["flow"] = chinampaData.fishtankoutflowflowRate;
  j["qf"] = chinampaData.fishtankoutQFactor;
  JsonObject p = j["power"].to<JsonObject>();
  p["rtc"] = chinampaData.rtcBatVolt;
  p["temp"] = chinampaData.microtemperature;
  JsonObject d = j["diag"].to<JsonObject>();
  d["boot"] = resetReasonName(esp_reset_reason());
  d["crash"] = lastCrash;
  d["heap"] = ESP.getFreeHeap();
  d["minHeap"] = ESP.getMinFreeHeap();
  d["wifiDrops"] = wifiDropCount;
  d["wifiReconnects"] = wifiReconnectCount;
  d["wifiDown"] = wifiDownSeconds;
  d["pullFails"] = sumpPullFailStreak;
  d["sumpRejects"] = sumpRejectCount;
  d["noise"] = noiseFloorDbm;
  d["learned"] = learnedReport();
  // the status LEDs as the board shows them now, "#rrggbb" (2026-12-01, like Gloria's page)
  JsonArray l = j["leds"].to<JsonArray>();
  for (int i = 0; i < NUM_LEDS; i++) {
    char c[8];
    snprintf(c, sizeof(c), "#%02x%02x%02x", leds[i].r, leds[i].g, leds[i].b);
    l.add(c);
  }
  AsyncResponseStream *response = request->beginResponseStream("application/json");
  response->addHeader("Cache-Control", "no-store");
  serializeJson(j, *response);
  request->send(response);
}

// the end of the event log: the newest ~8 KB (the current file, topped up from the previous one)
void webEventLog(AsyncWebServerRequest *request) {
  const size_t want = 8192;
  String out;
  out.reserve(want + 256);
  out = "LastCrash=" + (lastCrash.length() ? lastCrash : String("none")) + "\n";
  if (fsMounted) {
    File cur = LittleFS.open(EVENT_LOG_FILE, "r");
    size_t curSize = cur ? cur.size() : 0;
    if (curSize < want) {
      File old = LittleFS.open(EVENT_LOG_OLD_FILE, "r");
      if (old) {
        size_t need = want - curSize;
        if (old.size() > need) {
          old.seek(old.size() - need);
          old.readStringUntil('\n');  // start on a whole line
        }
        out += old.readString();
        old.close();
      }
    }
    if (cur) {
      if (curSize > want) {
        cur.seek(curSize - want);
        cur.readStringUntil('\n');
      }
      out += cur.readString();
      cur.close();
    }
  } else {
    out += "(LittleFS not mounted - no event log)\n";
  }
  AsyncWebServerResponse *response = request->beginResponse(200, "text/plain; charset=utf-8", out);
  response->addHeader("Cache-Control", "no-store");
  request->send(response);
}

void webActionReply(AsyncWebServerRequest *request, bool ok, const char *msg) {
  String body = String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":\"" + msg + "\"}";
  request->send(ok ? 200 : 400, "application/json", body);
}

void webActionRequest(AsyncWebServerRequest *request) {
  if (!request->hasParam("do", true)) return webActionReply(request, false, "no action");
  if (webAction != WEB_ACTION_NONE) return webActionReply(request, false, "busy with the last one - try again");
  String what = request->getParam("do", true)->value();
  webActionFrom = request->client() ? request->client()->remoteIP().toString() : String("?");
  if (what == "clearpause") {
    webAction = WEB_ACTION_CLEAR_PAUSE;
    return webActionReply(request, true, "Clear pause sent - the page updates in a few seconds");
  }
  if (what == "testalert") {
    webAction = WEB_ACTION_TEST_ALERT;
    return webActionReply(request, true, "Test alert started (5 min)");
  }
  if (what == "setgps") {
    if (!request->hasParam("lat", true) || !request->hasParam("lon", true)) return webActionReply(request, false, "need lat and lon");
    float lat = request->getParam("lat", true)->value().toFloat(), lon = request->getParam("lon", true)->value().toFloat();
    if (fabs(lat) > 90 || fabs(lon) > 180 || (lat == 0 && lon == 0)) return webActionReply(request, false, "not a valid position");
    webActionArg1 = lat;
    webActionArg2 = lon;
    webAction = WEB_ACTION_SET_GPS;
    return webActionReply(request, true, "GPS saved");
  }
  if (what == "setqfactor") {
    float q = request->hasParam("q", true) ? request->getParam("q", true)->value().toFloat() : 0;
    if (q <= 0 || q > 10000) return webActionReply(request, false, "qFactor must be a positive number");
    webActionArg1 = q;
    webAction = WEB_ACTION_SET_QFACTOR;
    return webActionReply(request, true, "qFactor saved");
  }
  webActionReply(request, false, "unknown action");
}

// called before the first ChinampaWifiManager::start(), so these routes come first
void addWebPageRoutes() {
  if (webPageRoutesAdded) return;
  webPageRoutesAdded = true;
  AsyncWebServer &server = wifiManager.webServer();
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse(200, "text/html", WEB_PAGE_GZ, WEB_PAGE_GZ_LEN);
    response->addHeader("Content-Encoding", "gzip");
    response->addHeader("Cache-Control", "no-cache");
    request->send(response);
  });
  server.on("/api/state", HTTP_GET, webStateJson);
  server.on("/api/log", HTTP_GET, webEventLog);
  server.on("/api/action", HTTP_POST, webActionRequest);
}

// loop(): does what the page asked for
void handleWebAction() {
  uint8_t a = webAction;
  if (a == WEB_ACTION_NONE) return;
  String who = "the web page (" + webActionFrom + ")";
  if (a == WEB_ACTION_CLEAR_PAUSE) {
    // as ClearPause over LoRa: the next record (sent now) shows no pause code
    if (pauseCode != 0) eventLog("system pause " + String(pauseCode) + " cleared from " + who + " (fish reading " + String(chinampaData.fishTankMeasuredHeight) + ")");
    clearFishFault(who);
    pauseCode = 0;
    savePause();
    chinampaData.alertcode = 99;
    sendMessage();
  } else if (a == WEB_ACTION_TEST_ALERT) {
    startTestAlert(5, who.c_str());
    if (pauseCode == 0) {
      chinampaData.alertstatus = true;
      chinampaData.alertcode = CHINAMPA_ALERT_TEST;
    }
    sendMessage();
  } else if (a == WEB_ACTION_SET_GPS) {
    chinampaData.latitude = webActionArg1;
    chinampaData.longitude = webActionArg2;
    onGpsSaved(webActionArg1, webActionArg2);
    eventLog("GPS set to " + String(webActionArg1, 6) + "," + String(webActionArg2, 6) + " from " + who);
  } else if (a == WEB_ACTION_SET_QFACTOR) {
    double q = webActionArg1;
    secretManager.saveChinampaParameters(q);
    chinampaData.fishtankoutQFactor = webActionArg1;
    eventLog("fish qFactor set to " + String(webActionArg1, 2) + " from " + who);
  }
  webAction = WEB_ACTION_NONE;
}

void setup() {
  vitalSigns.captureBoot();  // reset reason only, no I/O
  Serial.begin(115200);
  Serial.println("Chinampa firmware version " + String(firmwareVersion) + " built " FIRMWARE_BUILD_TIME);
  Wire.begin();

  //
  // data from cofiguration
  //
  double latitude = -37.13305556;
  double longitude = 144.47472222;

  secretManager.getDeviceConfig(chinampaData.devicename, chinampaData.deviceshortname, timezone, latitude, longitude);
  // The saved position goes into the packet (2026-11-11): until now it was read and dropped, so
  // chinampaData kept ChinampaData.h's default (-37.17139, 144.48861) whatever was configured.
  chinampaData.latitude = latitude;
  chinampaData.longitude = longitude;
  secretManager.saveWifiParameters("SumpTrough", "", "Chinampa", "",  "Chinampa", true);
  double fishq = 63;
  secretManager.getChinampaParameters(fishq);
  chinampaData.fishtankoutQFactor = fishq;
  loadPauseSettings();  // a system pause survives a reboot (2026-11-23)
  loadLearned();             // the learned spill-protection limits
  pinMode(FISH_TANK_OUTFLOW_FLOW_METER, INPUT_PULLUP);
  flowMeterPulseCount = 0;
  chinampaData.fishtankoutflowflowRate = 0.0;
  // flowMilliLitres = 0;
  //  totalMilliLitres = 0;
  // flowMeterPreviousMillis = 0;
  attachInterrupt(digitalPinToInterrupt(FISH_TANK_OUTFLOW_FLOW_METER), fishTankOutflowPulseCounter, FALLING);

  FastLED.addLeds<WS2812, LED_PIN, GRB>(leds, NUM_LEDS);
  for (int i = 0; i < NUM_LEDS; i++) {
    leds[i] = CRGB(255, 255, 0);
  }
  FastLED.show();
  // put your setup code here, to run once:
  display1.setBrightness(0x0f);
  display2.setBrightness(0x0f);
  display1.clear();
  display2.clear();

  pinMode(TANK_LEVEL_TRIGGER, OUTPUT);
  pinMode(TANK_LEVEL_ECHO, INPUT);
  pinMode(PUMP_RELAY_PIN, OUTPUT);  // set up interrupt%20Pin
  pinMode(FISH_OUTPUT_SOLENOID_RELAY, OUTPUT);

  pinMode(RTC_CLK_OUT, INPUT_PULLUP);  // set up interrupt%20Pin
  digitalWrite(RTC_CLK_OUT, HIGH);     // turn on pullup resistors
  // attach interrupt%20To set_tick_tock callback on rising edge of INT0
  attachInterrupt(digitalPinToInterrupt(RTC_CLK_OUT), clockTick, RISING);
  timeManager.start();
  timeManager.PCF8563osc1Hz();
  currentTimerRecord = timeManager.now();
  chinampaData.secondsTime = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
  vitalSigns.recordBoot(chinampaData.secondsTime);
  fsMounted = LittleFS.begin(false);  // no format: the web UI files live there
  eventLog(String("boot reason=") + resetReasonName(esp_reset_reason()) + (fsMounted ? "" : " (LittleFS not mounted, log not saved)"));
  if (fsMounted) recordCoreDump();
  WiFi.onEvent(onWifiEvent);
  String deviceshortname = "CHIN";
  deviceshortname.toCharArray(chinampaData.deviceshortname, deviceshortname.length() + 1);

  String devicename = "Chinampa";
  devicename.toCharArray(chinampaData.devicename, devicename.length() + 1);

  microTempSensor.begin();
  microTempSensor.setWaitForConversion(false);  // Don't block during conversion
  microTempSensor.setResolution(9);
  // 2026-10-30: the serial number is the efuse MAC, as the factory records it (was this sensor's ID)
  DeviceSerial::fill(chinampaData.serialnumberarray);
  serialNumber = DeviceSerial::toString(chinampaData.serialnumberarray);

  Serial.print("serial number:");
  Serial.println(serialNumber);


  for (uint8_t i = 0; i < 12; i++) {
    chinampaData.sensorstatus[i] = false;
  }

  SPI.begin(SCK, MISO, MOSI);
  pinMode(LoRa_SS, OUTPUT);
  pinMode(LORA_RESET, OUTPUT);
  pinMode(LORA_DI0, INPUT);
  digitalWrite(LoRa_SS, HIGH);
  LoRa.setPins(LoRa_SS, LORA_RESET, LORA_DI0);
  for (int i = 0; i < NUM_LEDS; i++) {
    leds[i] = CRGB(0, 0, 0);
  }
  leds[0] = CRGB(255, 255, 0);
  leds[1] = CRGB(255, 255, 0);
  leds[2] = CRGB(255, 255, 0);
  FastLED.show();
  const uint8_t lora[] = {
    TSEG_F | TSEG_E | TSEG_D,                            // L
    TSEG_E | TSEG_G | TSEG_C | TSEG_D,                   // o
    TSEG_E | TSEG_G,                                     // r
    TSEG_A | TSEG_B | TSEG_C | TSEG_E | TSEG_F | TSEG_G  // A
  };

  const uint8_t on[] = {
    TSEG_E | TSEG_G | TSEG_C | TSEG_D,  // o
    TSEG_C | TSEG_E | TSEG_G            // n
  };

  const uint8_t off[] = {
    TSEG_E | TSEG_G | TSEG_C | TSEG_D,  // o
    TSEG_A | TSEG_G | TSEG_E | TSEG_F,  // F
    TSEG_A | TSEG_G | TSEG_E | TSEG_F   // F
  };

  display1.setSegments(lora, 4, 0);
  Serial.println("about to start LoRa");
  if (!LoRa.begin(433E6)) {
    Serial.println("Starting LoRa failed!");
    while (1)
      ;
    leds[1] = CRGB(255, 0, 0);
    display2.setSegments(off, 3, 0);
  } else {
    Serial.println("Starting LoRa worked!");
    leds[1] = CRGB(0, 0, 255);
    display2.setSegments(on, 2, 0);
    loraActive = true;
    chinampaData.loraActive = loraActive;
  }

    LoRa.setTxPower(LORA_TX_POWER_DBM);
    LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
    linkHealth.begin(LORA_TX_POWER_DBM, LORA_SPREADING_FACTOR, sizeof(ChinampaData));
    LoRa.enableCrc();
    LoRa.setSignalBandwidth(125E3);
  FastLED.show();
  // delay(1000);



  display1.clear();
  display2.clear();

  //tankAndFlowSensorController.begin(currentFunctionValue);

  operatingStatus = secretManager.getOperatingStatus();
  String grp = "9slwJcM9";  //secretManager.getGroupIdentifier();
  char gprid[16];
  grp.toCharArray(gprid, 16);
  strcpy(chinampaData.groupidentifier, gprid);

  String identifier = "Chinampa";
  char ty[25];
  identifier.toCharArray(ty, 25);
  strcpy(chinampaData.deviceTypeId, ty);

  chinampaConfigData.fieldId = secretManager.getFieldId();

  if (!initiatedWifi) {
    Serial.print(F("Before Starting Wifi"));
    wifiManager.setGpsSavedCallback(onGpsSaved);  // the page's GPS form is kept across reboots (2026-11-11)
    addWebPageRoutes();                           // v7 page at "/" - before start() adds the old routes
    wifiManager.start();
    initiatedWifi = true;
  }
  Serial.println("Started wifi");


  bool stationmode = wifiManager.getStationMode();
  chinampaData.internetAvailable =wifiManager.getInternetAvailable();

  Serial.print("Starting wifi stationmode=");
  Serial.print(stationmode);

  Serial.print("  internetAvailable=");
  Serial.println(chinampaData.internetAvailable);


    serialNumber =wifiManager.getMacAddress();
  wifiManager.setSerialNumber(serialNumber);
  wifiManager.setLora(loraActive);
  String ssid = wifiManager.getSSID();
  String ipAddress = "";
  uint8_t ipi;
  if (stationmode) {
    ipAddress = wifiManager.getIpAddress();
    Serial.print("line 430 ipaddress=");
    Serial.println(ipAddress);

    if (ipAddress == "" || ipAddress == "0.0.0.0") {
      setApMode();
    } else {
      setStationMode(ipAddress);
    }
  } else {
    setApMode();
  }



  internetAvailable = false;//wifiManager.getInternetAvailable();

  pinMode(RTC_BATT_VOLT, INPUT);
  //pinMode(OP_MODE, INPUT_PULLUP);

  if (loraActive) {
    // LoRa_rxMode();
    // LoRa.setSyncWord(0xF3);
    attachInterrupt(digitalPinToInterrupt(LORA_DI0), onLoraDio0, RISING);
    // put the radio into receive mode
    LoRa.receive();
  }

  opmode = digitalRead(OP_MODE);
  if (loraActive) {
    leds[1] = CRGB(0, 0, 255);
  } else {
    leds[1] = CRGB(0, 0, 0);
  }
  leds[2] = CRGB(255, 255, 0);
  FastLED.show();

  display1.showNumberDec(0, false);
  display2.showNumberDec(0, false);
  requestTempTime = millis();

  dsUploadTimer.start();

  digitalWrite(PUMP_RELAY_PIN, LOW);
  digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
  leds[3] = CRGB(255, 0, 0);
  leds[4] = CRGB(255, 0, 0);
  leds[5] = CRGB(255, 0, 0);
  leds[6] = CRGB(255, 0, 0);
  leds[7] = CRGB(255, 0, 0);
  Serial.println("Going red because fish data is stale,chinampaData.secondsSinceLastFishTankData=" + String(chinampaData.secondsSinceLastFishTankData));
  FastLED.show();
  chinampaData.alertstatus = true;
  chinampaData.alertcode = 1;
  chinampaData.secondsSinceLastSumpTroughData = 99;
  chinampaData.secondsSinceLastFishTankData = 99;

  Serial.println("Ok-Ready");
}


void loop() {
  // put your main code here, to run repeatedly:
  handleWebAction();  // Clear pause etc. from the web page (2026-12-01)
  if (loraDio0Fired) {
    loraDio0Fired = false;
    int packetSize = LoRa.parsePacket();
    if (packetSize > 0) {
      loraPacketSize = packetSize;
      loraReceived = true;
      loraRxAtMs = millis();
      linkHealth.noteRxPacket();
    } else {
      // Every TX clears loraDio0Fired after its TX done, so this is a packet that failed its CRC
      // (a collision, or a sender too weak - or too close and overloading the receiver).
      linkHealth.noteRxCrcError();
      LoRa_rxMode();  // back to continuous receive
    }
  }
  if (clockTicked) {
    portENTER_CRITICAL(&mux);
    clockTicked = false;
    portEXIT_CRITICAL(&mux);
    secondsSinceLastDataSampling++;
    currentTimerRecord = timeManager.now();
    wifiManager.setCurrentTimerRecord(currentTimerRecord);
    chinampaData.secondsTime = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
    //  Serial.println("chinampaData.secondsSinceLastSumpTroughData=" +  String(chinampaData.secondsSinceLastSumpTroughData));
    chinampaData.secondsSinceLastFishTankData++;
    chinampaData.secondsSinceLastSumpTroughData++;
    dsUploadTimer.tick();
    // Idle-channel noise, once a second - only while nothing is waiting to be read
    if (loraActive && !loraDio0Fired && !loraReceived) {
      int idleRssi = LoRa.rssi();
      linkHealth.noteNoiseSample(idleRssi);
      noteNoiseFloor(idleRssi);  // the busy-channel threshold (performCAD)
    }
    checkWifi();
    if (currentTimerRecord.hour != loraRxHour) {  // hour changed (robust to a missed :00 tick)
      if (loraRxHour != 255) {
        const LinkHealthRecord &t = linkHealth.totals();
        eventLog("lora rx last hour: fish=" + String(loraRxFish) + " sump=" + String(loraRxSump) + " other=" + String(loraRxOther) +
                 " | wifi drops since boot=" + String(wifiDropCount) +
                 " | lora tx since boot: scheduled=" + String(t.dataScheduled) + " sent=" + String(t.dataSent) +
                 " busyExhausted=" + String(t.busyExhausted) + " failed=" + String(t.txFailed) + " missed=" + String(t.slotsMissed) +
                 " crcErrors=" + String(t.rxCrcErrors));
      }
      loraRxHour = currentTimerRecord.hour;
      loraRxFish = loraRxSump = loraRxOther = 0;
    }

    if (currentTimerRecord.second == 0) {
      //Serial.println(F("new minute"));

      if (currentTimerRecord.minute == 0) {
        //    Serial.println(F("New Hour"));
        if (currentTimerRecord.hour == 0) {
          //  Serial.println(F("New Day"));
        }
      }
    }
  }

  if (loraReceived) {
    //Serial.printf("lora recive Free Heap: %d \n", xPortGetFreeHeapSize());
    //    Serial.printf("lora recive loraPacketSize: %d \n", loraPacketSize);
    //    Serial.println("");
    processLora(loraPacketSize);
    LoRa_rxMode();  // parsePacket() leaves the radio idle after a packet
    //
    // check to see if the sensor malfunction
    //


    loraReceived = false;
    //    bool show = false;
    //    currentPalette = RainbowStripeColors_p;
    //    currentBlending = NOBLEND;
    //    if (!inSerial){
    //   //   performLedShow(250);
    //   ledShowDuration = 250;  // Set desired duration in milliseconds
    //    runLedShow = true;    // Set flag to trigger the show
  }

  if (dsUploadTimer.status() && internetAvailable) {
    //char secret[27];
    String secret = "J5KFCNCPIRCTGT2UJUZFSMQK";
    leds[2] = CRGB(0, 255, 0);


    TOTP totp = TOTP(secret.c_str());
    char totpCode[7];  //get 6 char code

    long timeVal = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
    long code = totp.gen_code(timeVal);
    Serial.print("timeVal=");
    Serial.print(timeVal);

    Serial.print("totp=");
    Serial.print(code);
    chinampaData.dsLastUpload = timeVal;

    //wifiManager.setCurrentToTpCode(code);
    bool uploadok =false; //wifiManager.uploadDataToDigitalStables();
    if (uploadok) {
      leds[2] = CRGB(0, 0, 255);
    } else {
      leds[2] = CRGB(255, 0, 0);
    }
    FastLED.show();

    dsUploadTimer.reset();
  }



  if (secondsSinceLastDataSampling >= chinampaData.dataSamplingSec) {
    if (loraActive) {
      leds[1] = CRGB(0, 255, 0);
    }
    FastLED.show();
    readSensorData();
    secondsSinceLastDataSampling = 0;
  }


  FastLED.show();
  // 7-segment rotation (2026-11-29, was: by clock second - fish/flow/temperature 10 s each, alert only
  // :55-:00 since :25 was taken by an empty branch): fish 4 s, flow 4 s, temperature 4 s, then the alert
  // 7 s, skipped while there is none. Timed by millis(), each screen drawn once when it comes up.
  static uint8_t displayScreen = 3;           // 0 fish, 1 flow, 2 temperature, 3 alert
  static uint32_t displayScreenMs = 0;
  bool drawScreen = false;
  if (displayScreenMs == 0 || millis() - displayScreenMs >= (displayScreen == 3 ? 7000UL : 4000UL)) {
    displayScreen = (displayScreen + 1) % 4;
    if (displayScreen == 3 && !chinampaData.alertstatus) displayScreen = 0;
    displayScreenMs = millis();
    if (displayScreenMs == 0) displayScreenMs = 1;
    drawScreen = true;
  }
  if (drawScreen && displayScreen == 0) {
    // leds[5] = CRGB(0, 255, 0);

    FastLED.show();
    const uint8_t fish[] = {
      TSEG_A | TSEG_E | TSEG_F | TSEG_G,                   // F
      TSEG_B | TSEG_C | TSEG_E | TSEG_F | TSEG_G,          // H
      TSEG_E | TSEG_F,                                     // I
      TSEG_A | TSEG_C | TSEG_D | TSEG_E | TSEG_F | TSEG_G  // G

    };
    if (cleareddisplay1) {
      cleareddisplay1 = false;
      display1.clear();
    }

    const uint8_t good[] = {
      TSEG_A | TSEG_C | TSEG_D | TSEG_E | TSEG_F | TSEG_G,  //G
      TSEG_C | TSEG_D | TSEG_E | TSEG_G,                    // o
      TSEG_C | TSEG_D | TSEG_E | TSEG_G,                    // o
      TSEG_B | TSEG_C | TSEG_D | TSEG_E | TSEG_G            // d

    };

    const uint8_t high[] = {
      TSEG_B | TSEG_C | TSEG_E | TSEG_F | TSEG_G,           // H
      TSEG_E | TSEG_F,                                      // I
      TSEG_A | TSEG_C | TSEG_D | TSEG_E | TSEG_F | TSEG_G,  // G
      TSEG_B | TSEG_C | TSEG_E | TSEG_F | TSEG_G            // H

    };

    const uint8_t low[] = {
      TSEG_D | TSEG_E | TSEG_F,           //L
      TSEG_C | TSEG_D | TSEG_E | TSEG_G,  // o
      TSEG_C | TSEG_D | TSEG_E,           // u
      0x00

    };
    const uint8_t staL[] = {
      TSEG_A | TSEG_C | TSEG_D | TSEG_F | TSEG_G,           // S
      TSEG_F | TSEG_D | TSEG_E | TSEG_G,                    // t
      TSEG_A | TSEG_C | TSEG_D | TSEG_E | TSEG_B | TSEG_G,  //a
      TSEG_D | TSEG_E | TSEG_F                              //L
    };

    display1.setSegments(fish, 4, 0);
    int fishtanklevel = (int)(chinampaData.fishTankMeasuredHeight * 100);
    //display2.showNumberDecEx(fishtanklevel, (0x80 >> 1), false);
    if (chinampaData.secondsSinceLastFishTankData > chinampaData.fishTankStaleDataSeconds) {
      display2.setSegments(staL, 4, 0);
    } else if (chinampaData.fishTankMeasuredHeight >= (chinampaData.fishTankHeight - chinampaData.minimumFishTankLevel)) {
      display2.setSegments(low, 4, 0);
    } else if (chinampaData.fishTankMeasuredHeight < (chinampaData.fishTankHeight - chinampaData.minimumFishTankLevel) && chinampaData.fishTankMeasuredHeight > (chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel)) {
      display2.setSegments(good, 4, 0);
    } else if (chinampaData.fishTankMeasuredHeight <= (chinampaData.fishTankHeight - chinampaData.maximumFishTankLevel)) {
      display2.setSegments(high, 4, 0);
    }

  } else if (drawScreen && displayScreen == 1) {
    // leds[4] = CRGB(0, 255, 0);
    FastLED.show();
    const uint8_t fflo[] = {
      TSEG_A | TSEG_F | TSEG_E | TSEG_G,  // F
      TSEG_A | TSEG_F | TSEG_E | TSEG_G,  // F
      TSEG_D | TSEG_E | TSEG_F,           //L
      TSEG_C | TSEG_D | TSEG_E | TSEG_G   // o
    };
    if (cleareddisplay1) {
      cleareddisplay1 = false;
      display1.clear();
    }
    display1.setSegments(fflo, 4, 0);
    int ftfr = (int)(chinampaData.fishtankoutflowflowRate * 100);
    display2.showNumberDecEx(ftfr, (0x80 >> 1), false);

  } else if (drawScreen && displayScreen == 2) {


    const uint8_t t2[] = {
      TSEG_B | TSEG_C | TSEG_D | TSEG_E | TSEG_F,  // U
      0x00,
      TSEG_F | TSEG_E | TSEG_D | TSEG_G,          // t
      TSEG_A | TSEG_D | TSEG_E | TSEG_F | TSEG_G  //E
    };

    if (cleareddisplay1) {
      cleareddisplay1 = false;
      display1.clear();
    }
    display1.setSegments(t2, 4, 0);
    int value1 = processDisplayValue(chinampaData.microtemperature, &displayData);
    if (displayData.dp > 0) {
      display2.showNumberDecEx(value1, (0x80 >> displayData.dp), false);
    } else {
      display2.showNumberDec(value1, false);
    }
    delay(100);
  } else if (drawScreen && displayScreen == 3) {

    const uint8_t alrt[] = {
      TSEG_A | TSEG_B | TSEG_C | TSEG_D | TSEG_E | TSEG_G,  // a
      TSEG_D | TSEG_E | TSEG_F,                             // L
      TSEG_G | TSEG_E,                                      //r
      TSEG_F | TSEG_E | TSEG_D | TSEG_G                     // t

    };

    if (cleareddisplay1) {
      cleareddisplay1 = false;
      display1.clear();
    }
    display1.setSegments(alrt, 4, 0);
    display2.showNumberDec(chinampaData.alertcode, false);
    delay(100);
  }

  // Data packet every LORA_SEND_INTERVAL_MS (2026-11-10, was: at clock seconds 5/25/45). A late
  // loop sends late instead of skipping, and whole intervals that passed unsent are counted as
  // missed slots (LinkHealthRecord.slotsMissed).
  if (loraActive) {
    unsigned long elapsed = millis() - lastLoraSendMs;
    if (lastLoraSendMs == 0 || elapsed >= LORA_SEND_INTERVAL_MS) {
      if (lastLoraSendMs != 0 && elapsed >= 2 * LORA_SEND_INTERVAL_MS) {
        linkHealth.noteSlotsMissed(elapsed / LORA_SEND_INTERVAL_MS - 1);
      }
      lastLoraSendMs = millis();
      leds[1] = CRGB(0, 0, 255);
      FastLED.show();
      sendMessage();
      if (vitalSigns.resetReportPending() || millis() - lastVitalSignsMs > VITAL_SIGNS_INTERVAL_MS) {
        sendVitalSigns();
      }
      leds[1] = CRGB(0, 255, 0);
      FastLED.show();
    }
  }
  sendPendingLoraRecords();

  if (Serial.available() != 0) {
    String command = Serial.readString();
    Serial.print(F("command="));
    Serial.println(command);
    if (command.startsWith("GetEventLog")) {
      printEventLog();
      Serial.println("Ok-GetEventLog");
    } else if (command.startsWith("GetLinkHealth")) {
      linkHealth.printJson(Serial, linkHealthNowSec());
      Serial.println("Ok-GetLinkHealth");
    } else if (command.startsWith("ClearEventLog")) {
      if (fsMounted) {
        LittleFS.remove(EVENT_LOG_FILE);
        LittleFS.remove(EVENT_LOG_OLD_FILE);
      }
      Serial.println("Ok-ClearEventLog");
    } else if (command.startsWith("Ping")) {
      Serial.println(F("Ok-Ping"));

    } else if (command.startsWith("printLastFishTankData")) {

      dataManager.printDigitalStablesData(fishTankDSD);
      Serial.println("Ok-printLastFishTankData");
      Serial.flush();
    } else if (command.startsWith("printLastSumpTroughData")) {

      dataManager.printDigitalStablesData(sumpTroughDSD);
      Serial.println("Ok-printLastFishTankData");
      Serial.flush();
    } else if (command.startsWith("printCurrentChinampaData")) {

      dataManager.printChinampaData(chinampaData);
      Serial.println("Ok-printCurrentDSDData");
      Serial.flush();
    } else if (command.startsWith("GetDeviceConfig")) {
      // double latitude = 0.0;
      // double longitude = 0.0;
      String timezoneStr = "AEST-10AEDT,M10.1.0,M4.1.0/3";
      double latitude = -37.13305556;
      double longitude = 144.47472222;
      secretManager.getDeviceConfig(chinampaData.devicename, chinampaData.deviceshortname, timezoneStr, latitude, longitude);
      Serial.print(chinampaData.devicename);
      Serial.print("#");
      Serial.print(chinampaData.deviceshortname);
      Serial.print("#");
      Serial.print(timezoneStr);
      Serial.print("#");
      Serial.print(chinampaData.latitude);
      Serial.print("#");
      Serial.print(chinampaData.longitude);
      Serial.print("#");
      Serial.println(F("Ok-GetDeviceSensorConfig"));
    } else if (command.startsWith("SetDeviceConfig")) {
      // SetDeviceConfig#Chinampa #CHIN #AEST-10AEDT,M10.1.0,M4.1.0/3#-37.13305556#144.47472222#
      String devicename = generalFunctions.getValue(command, '#', 1);
      String deviceshortname = generalFunctions.getValue(command, '#', 2);
      String timezone = generalFunctions.getValue(command, '#', 3);
      Serial.print("deviceshortname=");
      Serial.println(deviceshortname);
      double latitude = generalFunctions.stringToDouble(generalFunctions.getValue(command, '#', 4));
      double longitude = generalFunctions.stringToDouble(generalFunctions.getValue(command, '#', 5));

      uint8_t devicenamelength = devicename.length() + 1;
      devicename.toCharArray(chinampaData.devicename, devicenamelength);
      deviceshortname.toCharArray(chinampaData.deviceshortname, deviceshortname.length() + 1);

      secretManager.saveDeviceConfig(devicename, deviceshortname, timezone, latitude, longitude);
      chinampaData.latitude = latitude;  // live now, not only after a reboot (2026-11-11)
      chinampaData.longitude = longitude;

      Serial.println(F("Ok-SetDeviceSensorConfig"));
    } else if (command.startsWith("SetFishQFactor")) {
      // SetFishQFactor#<pulses per litre> (2026-11-12): the fish tank outflow meter's calibration, kept
      // across reboots. New value = current value x (Chinampa's reading / measured flow).
      double q = generalFunctions.stringToDouble(generalFunctions.getValue(command, '#', 1));
      if (q <= 0) {
        Serial.println("Failure-SetFishQFactor-need a positive number of pulses per litre (now " + String(chinampaData.fishtankoutQFactor, 2) + ")");
      } else {
        secretManager.saveChinampaParameters(q);
        chinampaData.fishtankoutQFactor = q;
        Serial.println("fishtankoutQFactor=" + String(chinampaData.fishtankoutQFactor, 2));
        Serial.println("Ok-SetFishQFactor");
      }
      Serial.flush();
    } else if (command.startsWith("ClearPause")) {
      // ends a system pause (alerts 11/12/13) once the fish tank sensor, solenoid and pump have been checked
      if (pauseCode != 0) eventLog("system pause " + String(pauseCode) + " cleared by command (fish reading " + String(chinampaData.fishTankMeasuredHeight) + ")");
      clearFishFault("command");
      pauseCode = 0;
      savePause();
      Serial.println("Ok-ClearPause");
      Serial.flush();
    } else if (command.startsWith("TestAlert")) {
      // TestAlert or TestAlert#<minutes>: alert code 14 for that long (default 5 min), pump and solenoid untouched
      int minutes = generalFunctions.getValue(command, '#', 1).toInt();
      startTestAlert(minutes > 0 && minutes < 60 ? minutes : 5, "serial");
      Serial.println("Ok-TestAlert");
      Serial.flush();
    } else if (command.startsWith("TestPause")) {
      // TestPause#<11|12|13>: a real pause (solenoid and pump off) to test the Emergency Channel end to end;
      // end it with ClearPause. Annabelle should raise it on her page and the phone within a pulse or two.
      int code = generalFunctions.getValue(command, '#', 1).toInt();
      if (code < ALERT_PAUSE_FISH_NOT_DRAINING || code > ALERT_PAUSE_FISH_NOT_FILLING) {
        Serial.println("Failure-TestPause-code 11, 12 or 13");
      } else {
        pauseCode = code;
        pauseFish = chinampaData.fishTankMeasuredHeight;
        savePause();
        digitalWrite(PUMP_RELAY_PIN, LOW);
        digitalWrite(FISH_OUTPUT_SOLENOID_RELAY, LOW);
        chinampaData.pumprelaystatus = false;
        chinampaData.fishtankoutflowsolenoidrelaystatus = false;
        chinampaData.alertstatus = true;
        chinampaData.alertcode = code;
        eventLog("system pause " + String(code) + " started by TestPause");
        sendMessage();
        Serial.println("Ok-TestPause");
      }
      Serial.flush();
    } else if (command.startsWith("GetSerialNumber")) {
      // 12-hex efuse MAC, as Daffodil (PaulaDeployer's Inspect / deploy packages)
      char sn[13];
      snprintf(sn, sizeof(sn), "%012llx", ESP.getEfuseMac());
      Serial.println(sn);
      Serial.flush();
    } else if (command.startsWith("SetProductDefinition")) {
      // SetProductDefinition#<name>#<powerSource>#<battery>#<pcbs>#<firmware> - as Daffodil (2026-11-23). PaulaDeployer
      // sends it at the end of a firmware upgrade; without it the upgrade ended with "could not GetProductDefinition".
      String pdName = generalFunctions.getValue(command, '#', 1);
      String pdPowerSource = generalFunctions.getValue(command, '#', 2);
      String pdBattery = generalFunctions.getValue(command, '#', 3);
      String pdPcbs = generalFunctions.getValue(command, '#', 4);
      String pdFirmware = generalFunctions.getValue(command, '#', 5);
      secretManager.saveProductDefinition(pdName, pdPowerSource, pdBattery, pdPcbs, pdFirmware, FIRMWARE_BUILD);
      Serial.println("Ok-SetProductDefinition");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("GetProductDefinition")) {
      // the same reply as Daffodil's, field for field, so PaulaDeployer reads it the same way
      String pdName, pdPowerSource, pdBattery, pdPcbs, pdFirmware;
      secretManager.getProductDefinition(pdName, pdPowerSource, pdBattery, pdPcbs, pdFirmware);
      unsigned long commissionDate = secretManager.getCommissionDate();
      if (commissionDate < 1704067200UL) {     // before 2024: the RTC's reset default, not a real date
        commissionDate = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
        secretManager.setCommissionDate(commissionDate);
      }
      String pdStationMode = secretManager.getStationMode() ? "Station" : "AccessPoint";
      unsigned long pdCurrentTime = timeManager.getCurrentTimeInSeconds(currentTimerRecord);
      char pdSerialNumberBuf[13];
      snprintf(pdSerialNumberBuf, sizeof(pdSerialNumberBuf), "%012llx", ESP.getEfuseMac());
      Serial.println("Ok-GetProductDefinition#" + pdName + "#" + pdPowerSource + "#" + pdBattery + "#" + pdPcbs + "#" + pdFirmware + "#" +
                     String(commissionDate) + "#" + secretManager.getSSID() + "#" + secretManager.getWifiPassword() + "#" +
                     secretManager.getSoftAPSSID() + "#" + secretManager.getSoftAPPASS() + "#" + secretManager.getHostName() + "#" +
                     pdStationMode + "#" + String(pdCurrentTime) + "#" + String(chinampaData.devicename) + "#" +
                     String(chinampaData.deviceshortname) + "#" + String(pdSerialNumberBuf) + "#" +
                     String(secretManager.getProductDefinitionBuild()) + "#" + String(FIRMWARE_BUILD));
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("GetFirmware")) {
      Serial.println("Version " + String(firmwareVersion) + " " FIRMWARE_BUILD_TIME);
      Serial.println(F("Ok-GetFirmware"));
      Serial.flush();
    } else if (command.startsWith("GetPause")) {
      Serial.println("pause=" + String(pauseCode) + (pauseCode ? String(" (") + pauseReason(pauseCode) + ", fish was " + String(pauseFish) + ")" : String("")) +
                     " sumpCeiling=" + String(sumpCeilingCm()));
      Serial.println("Ok-GetPause");
      Serial.flush();
    } else if (command.startsWith("GetLearned")) {
      Serial.println(learnedReport());
      Serial.println("Ok-GetLearned");
      Serial.flush();
    } else if (command.startsWith("ResetLearned")) {
      // after a new sensor, tank or pump: forget what was learned, back to the starting values
      resetLearned();
      saveLearned();
      eventLog("learned limits reset");
      Serial.println("Ok-ResetLearned");
      Serial.flush();
    } else if (command.startsWith("GetFishQFactor")) {
      Serial.println("fishtankoutQFactor=" + String(chinampaData.fishtankoutQFactor, 2));
      Serial.println("Ok-GetFishQFactor");
      Serial.flush();
    } else if (command.startsWith("SetDeviceName")) {
      String devicename = generalFunctions.getValue(command, '#', 1);
      uint8_t devicenamelength = devicename.length() + 1;
      devicename.toCharArray(chinampaData.devicename, devicenamelength);
      Serial.println(F("Ok-SetDeviceName"));
    } else if (command.startsWith("SetDeviceShortName")) {
      String deviceshortname = generalFunctions.getValue(command, '#', 1);
      uint8_t deviceshortnamelength = deviceshortname.length() + 1;
      deviceshortname.toCharArray(chinampaData.deviceshortname, deviceshortnamelength);
      Serial.print(F("digitalStablesData.deviceshortname="));
      Serial.println(chinampaData.deviceshortname);
      Serial.println(F("Ok-SetDeviceShortName"));
    } else if (command.startsWith("SetGroupId")) {
      String grpId = generalFunctions.getValue(command, '#', 1);
      secretManager.setGroupIdentifier(grpId);
      Serial.print(F("set group id to "));
      Serial.println(grpId);

      Serial.println(F("Ok-SetGroupId"));
    } else if (command.startsWith("GetWifiStatus")) {


      uint8_t status = wifiManager.getWifiStatus();
      Serial.print("WifiStatus=");
      Serial.println(status);


      Serial.println("Ok-GetWifiStatus");

    } else if (command.startsWith("ConfigWifiSTA")) {
      //ConfigWifiSTA#ssid#password
      //ConfigWifiSTA#MainRouter24##VisualizerTestHome#
     // ConfigWifiSTA#SumpTrough##Chinampa#
      String ssid = generalFunctions.getValue(command, '#', 1);
      String password = generalFunctions.getValue(command, '#', 2);
      String hostname = generalFunctions.getValue(command, '#', 3);
      bool staok = wifiManager.configWifiSTA(ssid, password, hostname);
      secretManager.saveWifiParameters("SumpTrough", "", "Chinampa", "",  "Chinampa", true);
      if (staok) {
        leds[0] = CRGB(0, 0, 255);
      } else {
        leds[0] = CRGB(255, 0, 0);
      }
      FastLED.show();
      Serial.println("Ok-ConfigWifiSTA");

    } else if (command.startsWith("ConfigWifiAP")) {
      //ConfigWifiAP#soft_ap_ssid#soft_ap_password#hostaname
      //ConfigWifiAP#Chinampa##Chinampa

      String soft_ap_ssid = generalFunctions.getValue(command, '#', 1);
      String soft_ap_password = generalFunctions.getValue(command, '#', 2);
      String hostname = generalFunctions.getValue(command, '#', 3);

      bool stat =wifiManager.configWifiAP(soft_ap_ssid, soft_ap_password, hostname);
      if (stat) {
        leds[0] = CRGB(0, 255, 0);
      } else {
        leds[0] = CRGB(255, 0, 0);
      }
      FastLED.show();
      Serial.println("Ok-ConfigWifiAP");

    } else if (command.startsWith("GetOperationMode")) {
      uint8_t switchState = digitalRead(OP_MODE);
      if (switchState == LOW) {
        Serial.println(F("PGM"));
      } else {
        Serial.println(F("RUN"));
      }
    } else if (command.startsWith("SetTime")) {
      //SetTime#24#10#19#4#17#32#00
      timeManager.setTime(command);
      Serial.println("Ok-SetTime");

    } else if (command.startsWith("SetFieldId")) {
      // fieldId= GeneralFunctions::getValue(command, '#', 1).toInt();
    } else if (command.startsWith("GetTime")) {
      timeManager.printTimeToSerial(currentTimerRecord);
      Serial.flush();
      Serial.println("Ok-GetTime");
      Serial.flush();
    } else if (command.startsWith("GetCommandCode")) {
      long code = 123456;  //secretManager.generateCode();
      //
      // patch a bug in the totp library
      // if the first digit is a zero, it
      // returns a 5 digit number
      if (code < 100000) {
        Serial.print("0");
        Serial.println(code);
      } else {
        Serial.println(code);
      }

      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("VerifyUserCode")) {
      String codeInString = generalFunctions.getValue(command, '#', 1);
      long userCode = codeInString.toInt();
      boolean validCode = true;  //secretManager.checkCode( userCode);
      String result = "Failure-Invalid Code";
      if (validCode) result = "Ok-Valid Code";
      Serial.println(result);
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("GetSecret")) {
      uint8_t switchState = digitalRead(OP_MODE);
      if (switchState == LOW) {
        //  char secretCode[SHARED_SECRET_LENGTH];
        String secretCode = secretManager.readSecret();
        Serial.println(secretCode);
        Serial.println("Ok-GetSecret");
      } else {
        Serial.println("Failure-GetSecret");
      }
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("SetSecret")) {
      uint8_t switchState = digitalRead(OP_MODE);
      if (switchState == LOW) {
        //SetSecret#IZQWS3TDNB2GK2LO#6#30
        String secret = generalFunctions.getValue(command, '#', 1);
        int numberDigits = generalFunctions.getValue(command, '#', 2).toInt();
        int periodSeconds = generalFunctions.getValue(command, '#', 3).toInt();
        secretManager.saveSecret(secret, numberDigits, periodSeconds);
        Serial.println("Ok-SetSecret");
        Serial.flush();
        delay(delayTime);
      } else {
        Serial.println("Failure-SetSecret");
      }


    } else if (command == "Flush") {
      while (Serial.read() >= 0)
        ;
      Serial.println("Ok-Flush");
      Serial.flush();
    } else if (command.startsWith("PulseStart")) {
      //inPulse=true;
      Serial.println("Ok-PulseStart");
      Serial.flush();
      delay(delayTime);

    } else if (command.startsWith("PulseFinished")) {
      //  inPulse=false;
      Serial.println("Ok-PulseFinished");
      Serial.flush();
      delay(delayTime);

    } else if (command.startsWith("IPAddr")) {
      //  currentIpAddress = generalFunctions.getValue(command, '#', 1);
      Serial.println("Ok-IPAddr");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("SSID")) {
      String currentSSID = generalFunctions.getValue(command, '#', 1);
      wifiManager.setCurrentSSID(currentSSID.c_str());
      Serial.println("Ok-currentSSID");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("GetIpAddress")) {
     Serial.println(wifiManager.getIpAddress());
      Serial.println("Ok-GetIpAddress");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("RestartWifi")) {
      wifiManager.restartWifi();
      Serial.println("Ok-restartWifi");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("HostMode")) {
      Serial.println("Ok-HostMode");
      Serial.flush();
      delay(delayTime);
      isHost = true;
    } else if (command.startsWith("NetworkMode")) {
      Serial.println("Ok-NetworkMode");
      Serial.flush();
      delay(delayTime);
      isHost = false;
    } else if (command.startsWith("GetSensorData")) {


    //    Serial.print(wifiManager.getSensorData());
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("AsyncData")) {
      Serial.print("AsyncCycleUpdate#");
      Serial.println("#");
      Serial.flush();
      delay(delayTime);
    } else if (command.startsWith("GetLifeCycleData")) {
      Serial.println("Ok-GetLifeCycleData");
      Serial.flush();
    } else if (command.startsWith("GetWPSSensorData")) {
      Serial.println("Ok-GetWPSSensorData");
      Serial.flush();
    } else {
      //
      // call read to flush the incoming
      //
      Serial.println("Failure-Command Not Found-" + command);
      Serial.flush();
      delay(delayTime);
    }
    LoRa_rxMode();
  }
}


void setStationMode(String ipAddress) {
  Serial.println("settting Station mode, address ");
  Serial.println(ipAddress);
  leds[0] = CRGB(0, 0, 255);
  FastLED.show();
  const uint8_t ip[] = {
    TSEG_F | TSEG_E,                            // I
    TSEG_F | TSEG_G | TSEG_A | TSEG_B | TSEG_E  // P
  };
  uint8_t ipi;
  for (int i = 0; i < 4; i++) {
    ipi = GeneralFunctions::getValue(ipAddress, '.', i).toInt();
    display1.showNumberDec(ipi, false);
    delay(1000);
  }
}

void setApMode() {

  leds[0] = CRGB(0, 0, 255);
  FastLED.show();
  Serial.println("settting AP mode");
  //
  // set ap mode
  //
  wifiManager.configWifiAP("Chinampa", "", "Chinampa");
  String apAddress =wifiManager.getApAddress();
  Serial.println("settting AP mode, address ");
  Serial.println(apAddress);
  const uint8_t ap[] = {
    TSEG_F | TSEG_G | TSEG_A | TSEG_B | TSEG_C | TSEG_E,  // A
    TSEG_F | TSEG_G | TSEG_A | TSEG_B | TSEG_E            // P
  };
  display1.setSegments(ap, 2, 0);
  delay(1000);
  uint8_t ipi;

  for (int i = 0; i < 4; i++) {
    ipi = GeneralFunctions::getValue(apAddress, '.', i).toInt();
    display1.showNumberDec(ipi, false);
    delay(1000);
  }
  for (int i = 2; i < NUM_LEDS; i++) {
    leds[i] = CRGB(0, 0, 0);
  }
  leds[0] = CRGB(0, 255, 0);
  if (loraActive) {
    leds[1] = CRGB(0, 0, 255);
  } else {
    leds[1] = CRGB(255, 0, 0);
  }

  FastLED.show();
}




