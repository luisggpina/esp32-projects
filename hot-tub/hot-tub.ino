// Copyright 2024 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * Hot tub controller for a Seeed XIAO ESP32-C6, running as a Zigbee router
 * paired with Hubitat (see hubitat_driver.groovy for the parent driver).
 *
 * Based off the sample created by Jan Procházka (https://github.com/P-R-O-C-H-Y/)
 *
 * Modified from Espressif's Zigbee_Temperature_Sensor example to read four
 * DS18B20 probes, switch three relays and show the readings on an OLED.
 *
 * Zigbee endpoints:
 *   10-13  Temperature Measurement, one per entry in probes[]
 *   14-16  On/Off for the big pump, circulation pump and heater (relays[])
 *   17     On/Off for the screen (no relay)
 *   18     On/Off for maintenance mode (no relay)
 *   19-27  Analog Output, one per entry in settings[] (written by the hub)
 *
 * Everything the board sends goes straight to the hub (coordinator 0x0000,
 * endpoint 1), so nothing depends on bindings, and nothing needs configuring again
 * after a power loss or a Zigbee network rebuild.
 *
 * Wiring:
 *   D2     1-Wire bus for all four DS18B20s, 4.7k pull-up to 3V3
 *   D4/D5  SH1106 OLED (I2C SDA/SCL)
 *   D7     heater relay
 *   D8     circulation pump relay
 *   D9     big pump relay
 *   BOOT   short press: report all temperatures now;
 *          hold 3 s: factory-reset Zigbee and leave the network
 *
 * Build with Zigbee mode ZCZR (coordinator/router) and the zigbee_zczr
 * partition scheme; the sketch refuses to compile in any other Zigbee mode.
 */

#include <Arduino.h>
#ifndef ZIGBEE_MODE_ZCZR
#error "Zigbee coordinator/router mode is not selected in Tools->Zigbee mode"
#endif

#include "Zigbee.h"
#include <Wire.h>
#include <OneWireESP32.h>

#include <esp_task_wdt.h>
#include <atomic>

#include <Preferences.h>

#include <U8g2lib.h>

// SH1106 128x64 on I2C (D4 = SDA, D5 = SCL), full frame buffer
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

/* Zigbee temperature sensor configuration */
uint8_t button = BOOT_PIN;

// Settings Hubitat can change, one Analog Output endpoint each (settings[i] ->
// endpoint 19 + i), kept in flash (NVS) so the board keeps them across reboots and
// power loss and works without the hub. They're in the units the hub uses. Every
// value is rounded to its step and clamped to its range when it's loaded or
// written, whatever the hub sends, and an off threshold always stays at least
// 0.5 °F past its on threshold: writing an on threshold moves its off threshold if
// needed, and an off threshold can't be written past its on threshold. The board
// reports each value it applies back to the hub. The tasks read them while loop()
// writes them, hence the atomics.
// Keep the order in sync with SETTINGS in hubitat_driver.groovy.
struct Setting {
  const char *key;  // NVS key, at most 15 characters
  float min, max, step, def;
  std::atomic<float> value;
};
Setting settings[] = {
  {"purgeIdleH",  1,    24,    1,   4,   4},    // purge a pump idle this long (h)
  {"purgeRunS",   10,   300,   1,   30,  30},   // for this long (s)
  {"freezeOnF",   33,   50,    0.1, 35,  35},   // freeze protection on below (°F)
  {"freezeOffF",  33.5, 55,    0.1, 36,  36},   // and off above (°F)
  {"hotOnF",      80,   110,   0.1, 110, 110},  // over-temperature on at or above (°F)
  {"hotOffF",     70,   109.5, 0.1, 108, 108},  // and off below (°F)
  {"reportDF",    0.1,  5,     0.1, 0.5, 0.5},  // report a probe that changed this much (°F)
  {"reportMinS",  0,    600,   1,   30,  30},   // at most this often per probe (s, 0 = every reading)
  {"reportMaxS",  0,    3600,  1,   300, 300},  // and at least this often (s, 0 = never)
};
enum : uint8_t {  // indices into settings[]; each on threshold right before its off one
  S_PURGE_IDLE_H, S_PURGE_RUN_S, S_FREEZE_ON_F, S_FREEZE_OFF_F,
  S_HOT_ON_F, S_HOT_OFF_F, S_REPORT_DELTA_F, S_REPORT_MIN_S, S_REPORT_MAX_S,
};
const uint8_t N_SETTINGS = sizeof(settings) / sizeof(*settings);
const uint8_t SETTINGS_EP = 19;  // endpoint of settings[0]

// One entry per probe role. The addresses are assigned by probe setup and kept in
// flash (see loadProbes()); an entry left at 0 has no probe.
struct Probe {
  const char *label;  // shown on the OLED
  uint64_t addr;      // DS18B20 64-bit ROM address
};

// Probe roles, in setup order; probes[i] reports on endpoint 10 + i. The heater
// probe is whichever one is left after the other three are assigned.
Probe probes[] = {
  {"Outside", 0x0},
  {"Top",     0x0},
  {"Bottom",  0x0},
  {"Heater",  0x0},
};
enum : uint8_t { P_OUTSIDE, P_TOP, P_BOTTOM, P_HEATER };  // indices into probes[]

const float    SETUP_DELTA_C   = 2.0 / 1.8;  // 2 °F: a change this big picks the probe
const uint32_t SETUP_UNPLUG_MS = 5000;       // no good read this long = unplugged

// Temperature reports to the hub are sent by readProbes(), not left to the stack,
// and each probe is reported on its own: only a probe that has moved the report
// delta (S_REPORT_DELTA_F) since its last report is reported, at most once every
// S_REPORT_MIN_S. A change held back by that limit is sent with the probe's current
// value once the limit is up, unless the probe has come back within the delta of
// what was last sent. A probe that hasn't been reported for S_REPORT_MAX_S is
// reported anyway (a heartbeat, so a lost report doesn't leave the hub wrong for
// long; 0 turns it off). The reports go straight to the hub (see reportToHub()), so
// they don't depend on bindings, and every probe is reported as soon as the board
// (re)joins.

// Probe setup: ask for each role in turn (outside, water top, water bottom). The
// first unassigned probe that changes by more than 2 °F, or stops answering for 5 s
// and then answers again, gets that role. The heater is the probe left over. The bus
// is searched again on every cycle, because a single search sometimes misses probes,
// and every probe ever found is kept. The current mapping keeps being read and
// published meanwhile, and the new one is only used, and saved, at the end.
struct Candidate {
  uint64_t addr;
  bool taken;      // already given a role
  bool haveBase;   // have a reading since this role's prompt
  bool wasGone;    // stopped answering for SETUP_UNPLUG_MS since the prompt
  float base;      // reading when this role's prompt appeared
  uint32_t lastOk; // millis() of the last good read
  const char *role; // role name once assigned (for the screen), else nullptr
};

// Latest probe readings, shared between tasks.
//
// snapQ is a FreeRTOS queue of length 1 used as an atomic register (FreeRTOS calls
// this a "mailbox"): the sensor task is the only writer, any task may read.
//   - Write: xQueueOverwrite() replaces the single slot; it never blocks and never
//     queues up old values. Only valid on a queue of length 1.
//   - Read:  xQueuePeek() copies the slot out without removing it, so every reader
//     sees the latest snapshot.
// Both copy the whole struct inside the queue's critical section, so a reader gets
// either the old snapshot or the new one, never a mix of the two.
// Until the first write, xQueuePeek() fails: treat that as "no data", i.e. every
// probe is bad. The queue's memory is allocated once, in setup(), and never grows.
// Do not call these from an ISR (the ...FromISR variants exist for that).
struct Snapshot {
  float    temp[sizeof(probes) / sizeof(*probes)];  // °C, last good read
  bool     ok[sizeof(probes) / sizeof(*probes)];    // did the last read succeed?
  uint32_t at[sizeof(probes) / sizeof(*probes)];    // millis() of last good read;
                                                    // age = millis() - at, wrap-safe
};
QueueHandle_t snapQ;

// Set to make the sensor task run probe setup: at boot with no stored mapping,
// when a new probe appears on the bus, or after 5 "on" commands for the screen
// within 60 s.
std::atomic<bool> setupRequested{false};

// Set by the safety task, read by the display
std::atomic<bool> freezeActive{false};
std::atomic<bool> hotActive{false};

// The display task draws the status screen and owns the panel's power; the sensor
// task draws the setup screens. oledMutex keeps them from using the OLED at the
// same time, and setupActive tells the display task to leave the screen alone.
SemaphoreHandle_t oledMutex;
std::atomic<bool> setupActive{false};

// Set in setup() when the board has never joined a network (first pairing, or after
// a factory reset): the display task then shows the join progress.
std::atomic<bool> pairing{false};

// One Temperature Measurement endpoint per probe: probes[i] -> endpoint 10 + i
ZigbeeTempSensor zbTemp1 = ZigbeeTempSensor(10);
ZigbeeTempSensor zbTemp2 = ZigbeeTempSensor(11);
ZigbeeTempSensor zbTemp3 = ZigbeeTempSensor(12);
ZigbeeTempSensor zbTemp4 = ZigbeeTempSensor(13);
ZigbeeTempSensor *zbTemps[] = {&zbTemp1, &zbTemp2, &zbTemp3, &zbTemp4};
static_assert(sizeof(zbTemps) / sizeof(*zbTemps) == sizeof(probes) / sizeof(*probes),
              "need one Zigbee endpoint per probe");

// Outputs: one On/Off endpoint each, endpoints 14-18 (relays[i] -> endpoint 14 + i).
// The screen (17) and maintenance mode (18) have no relay. The pins drive the
// 4-channel opto-isolated DIN relay board, jumpered for high-level trigger, so
// HIGH = on, and the relays stay off while the ESP32 is unpowered or resetting.
// Keep the order in sync with RELAY_NAMES in hubitat_driver.groovy.
ZigbeePowerOutlet zbRelay1 = ZigbeePowerOutlet(14);
ZigbeePowerOutlet zbRelay2 = ZigbeePowerOutlet(15);
ZigbeePowerOutlet zbRelay3 = ZigbeePowerOutlet(16);
ZigbeePowerOutlet zbRelay4 = ZigbeePowerOutlet(17);  // screen on/off
ZigbeePowerOutlet zbRelay5 = ZigbeePowerOutlet(18);  // maintenance mode

struct Relay {
  const char *name;
  uint8_t pin;
  ZigbeePowerOutlet *ep;
  std::atomic<bool> on;  // current state; written only by the safety task, through setRelay()
};

const uint8_t NO_PIN = 0xFF;  // an output with no GPIO (screen, maintenance mode)

Relay relays[] = {
  {"Big pump",  D9, &zbRelay1},  // endpoint 14
  {"Circ pump", D8, &zbRelay2},  // endpoint 15
  {"Heater",    D7, &zbRelay3},  // endpoint 16
  {"Screen", NO_PIN, &zbRelay4, true},   // endpoint 17; starts on
  {"Maintenance", NO_PIN, &zbRelay5},   // endpoint 18; restored from flash at boot
};

enum : uint8_t { BIG_PUMP, CIRC_PUMP, HEATER, SCREEN, MAINT };  // indices into relays[], same order

// Maintenance mode, for working on the plumbing: the pumps and heater are turned
// off and stay off. Hubitat can't turn them on, and the purges and freeze
// protection don't run (the screen still works). It's kept in flash, so a reboot
// in the middle of it doesn't start a pump with the fittings apart. Turning it off
// leaves everything off; freeze protection resumes right away, and the purges an
// interval later.
static bool loadMaintenance() {
  Preferences prefs;
  prefs.begin("state", false);  // read-write: creates the namespace on first boot
  bool on = prefs.isKey("maint") && prefs.getBool("maint");
  prefs.end();
  return on;
}

static void saveMaintenance(bool on) {
  Preferences prefs;
  prefs.begin("state", false);
  prefs.putBool("maint", on);
  prefs.end();
}

// Purge: if the big pump hasn't run for the purge interval (S_PURGE_IDLE_H, 4 h by
// default), run it for the purge time (S_PURGE_RUN_S, 30 s) with the heater off, to
// keep it from sticking. The heater is left off afterwards. Any command from
// Hubitat ends a purge: the big pump goes off, and the command runs 1 s later.
// The circulation pump gets the same purge, without touching the heater (its flow
// alone doesn't fire the heater), and afterwards goes back to what Hubitat last
// asked for. Its first purge is half an interval after boot, so the two don't
// start together.
const uint32_t PURGE_GAP_MS  = 2000;   // heater off -> big pump on

// (Functions go below the structs: Arduino puts its generated prototypes right
// before the sketch's first function, and they use Snapshot and Candidate.)
static float setting(uint8_t i) { return settings[i].value; }
static uint32_t settingMs(uint8_t i) { return (uint32_t)(setting(i) * 1000); }  // a setting in s
static float toC(float f) { return (f - 32.0f) / 1.8f; }
static uint32_t purgeIdleMs() { return (uint32_t)(setting(S_PURGE_IDLE_H) * 3600) * 1000; }

// Freeze protection: below S_FREEZE_ON_F (35 °F) outside, the circulation pump is
// forced on and Hubitat can't turn it off; above S_FREEZE_OFF_F (36 °F) it's
// released, and goes back to what Hubitat last asked for. With no good outside
// reading for 5 min, assume it's freezing.
const uint32_t FREEZE_STALE_MS = 5UL * 60 * 1000;

// Over-temperature: at or above S_HOT_ON_F (110 °F, the most it can be set to) at
// the water top, the big pump is turned off (no flow, so the heater stops), and
// Hubitat can't turn it on again until the top is below S_HOT_OFF_F (108 °F). After
// that it stays off until Hubitat turns it on. With no good water top reading for
// 5 min, assume it's too hot.
const uint32_t HOT_STALE_MS = 5UL * 60 * 1000;

bool wasConnected = false;        // to spot a (re)join

// Relay commands from Hubitat, passed from the Zigbee task to the safety task,
// which is the only task that switches relays.
struct RelayCmd { uint8_t relay; bool on; };
QueueHandle_t cmdQ;
TaskHandle_t safetyTask = NULL;

// Switch relay r and tell Hubitat. Only the safety task calls this, both for
// Hubitat's commands and for the board's own changes (purge, safety checks).
// It sets the endpoint's On/Off attribute itself and sends an On/Off command to the
// hub, because the library doesn't report the board's own changes (seen in
// testing). The command goes straight to the hub (coordinator 0x0000, endpoint 1),
// so it doesn't depend on bindings.
static void setRelay(uint8_t r, bool on) {
  if (relays[r].pin != NO_PIN) digitalWrite(relays[r].pin, on ? HIGH : LOW);
  relays[r].on = on;
  log_i("%s (endpoint %u) %s", relays[r].name, 14 + r, on ? "on" : "off");

  if (!Zigbee.connected()) return;  // not joined yet: the join announcement will tell the hub

  // Keep the endpoint's On/Off attribute in step with the relay, and tell Hubitat:
  // send an On/Off command for the new state from this relay's endpoint to the hub
  // (coordinator 0x0000, endpoint 1), the way a Zigbee wall switch would. The
  // driver turns it into the child's switch event. (Attribute reports for On/Off
  // never reach the hub from this stack.)
  esp_zb_zcl_on_off_cmd_t cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.zcl_basic_cmd.src_endpoint = 14 + r;
  cmd.zcl_basic_cmd.dst_endpoint = 1;
  cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
  cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
  cmd.on_off_cmd_id = on ? ESP_ZB_ZCL_CMD_ON_OFF_ON_ID : ESP_ZB_ZCL_CMD_ON_OFF_OFF_ID;

  esp_zb_lock_acquire(portMAX_DELAY);
  esp_zb_zcl_set_attribute_val(14 + r, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                               ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &on, false);
  esp_zb_zcl_on_off_cmd_req(&cmd);
  esp_zb_lock_release();
}

// The stack only sends a Report Attributes command for an attribute that has an
// entry in its reporting table (the one Configure Reporting fills in); for any
// other attribute, esp_zb_zcl_report_attr_cmd_req() fails an assertion and the
// board reboots. This makes sure the entry exists, with no periodic reports (a
// maximum interval of 0) and a reportable change so large it's never reached
// (every byte 0x7F: about 326 °C for a temperature, 3.4e38 for a float), so the
// stack never reports anything by itself: every report comes from reportToHub().
// Call it with the Zigbee lock held. With overwrite, it replaces an existing
// entry (at boot, to undo reporting that an older driver configured). Returns
// whether the entry is there.
static bool noAutoReporting(uint8_t ep, uint16_t cluster, uint16_t attr, bool overwrite) {
  esp_zb_zcl_attr_location_info_t loc = {};
  loc.endpoint_id = ep;
  loc.cluster_id = cluster;
  loc.cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE;
  loc.manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;
  loc.attr_id = attr;
  if (!overwrite && esp_zb_zcl_find_reporting_info(loc) != nullptr) return true;

  esp_zb_zcl_reporting_info_t info;
  memset(&info, 0, sizeof(info));
  info.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
  info.ep = ep;
  info.cluster_id = cluster;
  info.cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE;
  info.attr_id = attr;
  info.u.send_info.min_interval = 1;
  info.u.send_info.max_interval = 0;
  info.u.send_info.def_min_interval = 1;
  info.u.send_info.def_max_interval = 0;
  memset(info.u.send_info.delta.data_buf, 0x7F, sizeof(info.u.send_info.delta.data_buf));
  info.dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID;
  info.manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;
  esp_err_t err = esp_zb_zcl_update_reporting_info(&info);
  if (err != ESP_OK) {
    log_e("reporting entry for endpoint %u failed: %s", ep, esp_err_to_name(err));
    return false;
  }
  if (!overwrite) log_w("reporting entry for endpoint %u was missing, added it", ep);
  return true;
}

// Send a Report Attributes command for one attribute of endpoint ep, with its
// current value, straight to the hub (coordinator 0x0000, endpoint 1), as
// setRelay() does for the On/Off commands. The library's report functions send to
// the bindings instead, and the board's binding table can be emptied (a Zigbee
// network rebuild did that) or fill up (it holds 16 entries), so nothing here
// depends on it. No default response is asked for: the hub would send one for
// every report, doubling the traffic, and the APS layer already acknowledges it.
static void reportToHub(uint8_t ep, uint16_t cluster, uint16_t attr) {
  if (!Zigbee.connected()) return;

  esp_zb_zcl_report_attr_cmd_t cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.zcl_basic_cmd.src_endpoint = ep;
  cmd.zcl_basic_cmd.dst_endpoint = 1;
  cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
  cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
  cmd.clusterID = cluster;
  cmd.attributeID = attr;
  cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
  cmd.manuf_specific = 0;
  cmd.dis_default_resp = 1;

  esp_zb_lock_acquire(portMAX_DELAY);
  // Without a reporting entry, esp_zb_zcl_report_attr_cmd_req() asserts
  esp_err_t err = noAutoReporting(ep, cluster, attr, false) ? esp_zb_zcl_report_attr_cmd_req(&cmd) : ESP_FAIL;
  esp_zb_lock_release();
  if (err != ESP_OK) log_w("report from endpoint %u failed: %s", ep, esp_err_to_name(err));
}

static void reportTemp(uint8_t p) {
  reportToHub(10 + p, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID);
}

/************************ Settings *****************************/
// One Analog Output endpoint per setting: settings[i] -> endpoint 19 + i
ZigbeeAnalog zbSet1(19), zbSet2(20), zbSet3(21), zbSet4(22), zbSet5(23),
             zbSet6(24), zbSet7(25), zbSet8(26), zbSet9(27);
ZigbeeAnalog *zbSettings[] = {&zbSet1, &zbSet2, &zbSet3, &zbSet4, &zbSet5,
                              &zbSet6, &zbSet7, &zbSet8, &zbSet9};
static_assert(sizeof(zbSettings) / sizeof(*zbSettings) == N_SETTINGS,
              "need one Zigbee endpoint per setting");

// Writes from Hubitat arrive in the Zigbee task. The callbacks only keep the value
// and set a bit; loop() applies them (clamping, flash, reporting back), so nothing
// slow or that takes the Zigbee lock runs in the Zigbee task.
std::atomic<float>    settingWrites[N_SETTINGS];
std::atomic<uint32_t> settingsWritten{0};  // bit i: settings[i] was written

template <uint8_t I> void onSettingWrite(float v) {
  settingWrites[I] = v;
  settingsWritten |= 1u << I;
}
void (*const settingCallbacks[])(float) = {
  onSettingWrite<0>, onSettingWrite<1>, onSettingWrite<2>, onSettingWrite<3>, onSettingWrite<4>,
  onSettingWrite<5>, onSettingWrite<6>, onSettingWrite<7>, onSettingWrite<8>,
};
static_assert(sizeof(settingCallbacks) / sizeof(*settingCallbacks) == N_SETTINGS,
              "need one callback per setting");

// v rounded and clamped for settings[i], kept past its on threshold if it's an off
// threshold. A value that isn't a number (NaN) gets the default.
static float clampSetting(uint8_t i, float v) {
  const Setting &s = settings[i];
  if (isnan(v)) v = s.def;
  float k = roundf(1.0f / s.step);  // 10 for 0.1, so 35.3 rounds to the float nearest 35.3
  v = roundf(v * k) / k;
  v = constrain(v, s.min, s.max);
  if (i == S_FREEZE_OFF_F) v = max(v, setting(S_FREEZE_ON_F) + 0.5f);
  if (i == S_HOT_OFF_F)    v = min(v, setting(S_HOT_ON_F) - 0.5f);
  return v;
}

// Load the settings from flash, in order, so each on threshold is loaded before
// its off threshold is checked against it. Called in setup(), before the tasks start.
static void loadSettings() {
  Preferences prefs;
  prefs.begin("settings", false);  // read-write: creates the namespace on first boot
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    float v = prefs.isKey(settings[i].key) ? prefs.getFloat(settings[i].key) : settings[i].def;
    settings[i].value = clampSetting(i, v);
    log_i("Setting %s = %g", settings[i].key, setting(i));
  }
  prefs.end();
}

static void saveSetting(uint8_t i) {
  Preferences prefs;
  prefs.begin("settings", false);
  prefs.putFloat(settings[i].key, setting(i));
  prefs.end();
}

// Put settings[i]'s value in its endpoint's attribute, where the hub reads it.
// Setting the attribute here doesn't call the write callback (only writes from
// the network do).
static void setSettingAttr(uint8_t i) {
  float v = setting(i);
  esp_zb_lock_acquire(portMAX_DELAY);
  esp_zb_zcl_set_attribute_val(SETTINGS_EP + i, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                               ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &v, false);
  esp_zb_lock_release();
}

// ...and report it to the hub
static void publishSetting(uint8_t i) {
  setSettingAttr(i);
  reportToHub(SETTINGS_EP + i, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID);
}

// Apply a value written by Hubitat to settings[i]: clamp it, keep it in flash if it
// changed, and report what was applied (even if nothing changed, so the hub always
// ends up with the board's value). Writing an on threshold can move its off
// threshold, which is then saved and reported too.
static void applySetting(uint8_t i, float requested) {
  float old = setting(i);
  float v = clampSetting(i, requested);
  if (fabsf(v - requested) > settings[i].step / 100) {
    log_w("Setting %s: %g isn't allowed, using %g", settings[i].key, requested, v);
  }
  settings[i].value = v;
  if (v != old) {
    log_i("Setting %s: %g -> %g", settings[i].key, old, v);
    saveSetting(i);
  }
  publishSetting(i);

  if (i == S_FREEZE_ON_F || i == S_HOT_ON_F) {
    uint8_t off = i + 1;  // the off threshold follows its on threshold
    float was = setting(off);
    float now = clampSetting(off, was);
    if (now != was) {
      log_i("Setting %s: %g -> %g (follows %s)", settings[off].key, was, now, settings[i].key);
      settings[off].value = now;
      saveSetting(off);
      publishSetting(off);
    }
  }
}

// Called from loop(): applies the writes from Hubitat, and reports every setting
// each time the board (re)joins.
static void handleSettings() {
  static bool wasConnected = false;
  bool connected = Zigbee.connected();
  if (connected && !wasConnected) {
    for (uint8_t i = 0; i < N_SETTINGS; i++) publishSetting(i);
  }
  wasConnected = connected;

  uint32_t written = settingsWritten.exchange(0);
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    if (written & (1u << i)) applySetting(i, settingWrites[i]);
  }
}

bool displayOk = false;

/************************ Temp sensor *****************************/
static bool assigned(uint64_t addr) {
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    if (probes[p].addr == addr) return true;
  }
  return false;
}

static float toF(float c) { return c * 1.8f + 32.0f; }

// A reading is shown if the probe had a good read in the last 30 s, so a single
// read error doesn't blank it.
static bool fresh(const Snapshot &s, uint8_t p) {
  return s.at[p] != 0 && millis() - s.at[p] < 30000;
}

// A status tile in the right column: filled when on, outlined when off. Leaves the
// draw color set for the icon (0 inside a filled tile, 1 otherwise).
static void tile(uint8_t y, bool on) {
  u8g2.setDrawColor(1);
  if (on) { u8g2.drawRBox(98, y + 1, 30, 14, 2); u8g2.setDrawColor(0); }
  else      u8g2.drawRFrame(98, y + 1, 30, 14, 2);
}

// n lines through (cx, cy), r pixels each way, evenly spaced from angle a: 2n spokes.
// Used for the impeller (n = 2) and the snowflake (n = 3).
static void spokes(uint8_t cx, uint8_t cy, uint8_t r, uint8_t n, float a) {
  for (uint8_t k = 0; k < n; k++) {
    float u = a + k * (float)M_PI / n;
    int dx = lroundf(r * cosf(u)), dy = lroundf(r * sinf(u));
    u8g2.drawLine(cx - dx, cy - dy, cx + dx, cy + dy);
  }
}

// The status screen. Left: the tub, with the water top temperature large near the
// surface and the bottom temperature on the floor. Right, top to bottom: outside,
// circulation pump (a snowflake during freeze protection), big pump, heater with
// its outlet temperature. A wrench in the tub's bottom right corner during
// maintenance mode. Everything that moves advances one step per frame (the
// display task draws 4 frames a second), and only while what it shows is running.
static void drawStatus(const Snapshot &s, uint32_t frame) {
  char buf[12];
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  // Tub, open at the top, with the water surface: a zigzag that drifts left while
  // either pump moves the water
  u8g2.drawVLine(0, 2, 62);
  u8g2.drawVLine(95, 2, 62);
  u8g2.drawHLine(0, 63, 96);
  uint32_t drift = (relays[BIG_PUMP].on || relays[CIRC_PUMP].on) ? frame : 0;
  for (uint8_t x = 2; x <= 94; x++) {
    int t = (x + 2 + drift) % 4;
    u8g2.drawPixel(x, 3 + abs(t - 2));
  }

  // Water top: whole degrees large, the tenth small, right-aligned so the
  // decimal doesn't move between 99 and 100
  u8g2.setFont(u8g2_font_logisoso38_tn);
  if (fresh(s, P_TOP)) {
    long t10 = lroundf(toF(s.temp[P_TOP]) * 10);
    snprintf(buf, sizeof(buf), "%ld", t10 / 10);
    u8g2.drawStr(72 - u8g2.getStrWidth(buf), 50, buf);
    u8g2.setFont(u8g2_font_helvB12_tn);
    snprintf(buf, sizeof(buf), ".%ld", labs(t10 % 10));
    u8g2.drawStr(74, 50, buf);
    u8g2.drawCircle(88, 14, 2);  // °
  } else {
    u8g2.drawStr(30, 50, "--");
  }

  // Water bottom, on the floor of the tub
  u8g2.setFont(u8g2_font_6x10_tf);
  if (fresh(s, P_BOTTOM)) snprintf(buf, sizeof(buf), "%.1f\xb0", toF(s.temp[P_BOTTOM]));
  else                    snprintf(buf, sizeof(buf), "--");
  u8g2.drawStr(4, 61, buf);

  // Outside: a tree and the whole degrees (no ° if it doesn't fit, e.g. -15)
  u8g2.drawTriangle(103, 1, 99, 8, 107, 8);
  u8g2.drawTriangle(103, 4, 98, 12, 108, 12);
  u8g2.drawBox(102, 12, 3, 3);
  if (fresh(s, P_OUTSIDE)) {
    snprintf(buf, sizeof(buf), "%ld", lroundf(toF(s.temp[P_OUTSIDE])));
    if (strlen(buf) < 3) strcat(buf, "\xb0");
  } else {
    snprintf(buf, sizeof(buf), "--");
  }
  u8g2.drawStr(110, 12, buf);

  // Circulation pump: a filter canister whose pleats scroll down while it runs, or
  // during freeze protection a snowflake turning 20° a frame (it repeats every 60°)
  tile(16, relays[CIRC_PUMP].on);
  if (freezeActive) {
    spokes(113, 24, 5, 3, (frame % 3) * (float)M_PI / 9);
  } else {
    u8g2.drawRFrame(109, 19, 9, 11, 1);
    uint8_t o = relays[CIRC_PUMP].on ? frame % 3 : 2;
    for (uint8_t y = 21 + o; y <= 27; y += 3) u8g2.drawHLine(111, y, 5);
  }

  // Big pump: a 4-blade impeller, turning 30° a frame while the pump runs (the
  // blades repeat every 90°, so 3 frames make a full cycle)
  tile(32, relays[BIG_PUMP].on);
  u8g2.drawCircle(113, 40, 5);
  spokes(113, 40, 5, 2, relays[BIG_PUMP].on ? (frame % 3) * (float)M_PI / 6 : 0);

  // Heater: a flame, flickering while it burns (heater on and the big pump giving
  // it flow), and the outlet temperature
  tile(48, relays[HEATER].on);
  bool burning = relays[HEATER].on && relays[BIG_PUMP].on;
  uint8_t tip = (burning && frame % 3 == 0) ? 52 : 50;  // the tip drops every 3rd frame
  u8g2.drawTriangle(104, tip, 101, 59, 107, 59);
  u8g2.drawDisc(104, 59, 3, U8G2_DRAW_LOWER_LEFT | U8G2_DRAW_LOWER_RIGHT);
  if (fresh(s, P_HEATER)) snprintf(buf, sizeof(buf), "%ld", lroundf(toF(s.temp[P_HEATER])));
  else                    snprintf(buf, sizeof(buf), "--");
  u8g2.drawStr(110, 60, buf);

  u8g2.setDrawColor(1);

  // Maintenance mode: a wrench in the bottom right corner of the tub
  if (relays[MAINT].on) {
    u8g2.setFont(u8g2_font_open_iconic_embedded_1x_t);
    u8g2.drawGlyph(85, 62, 'H');  // 'H' is the wrench in this font
  }

  u8g2.sendBuffer();
}

// A two-line message in place of the status screen, with dots that keep moving so
// it's clear the board hasn't hung.
static void drawMessage(const char *title, const char *detail, uint32_t frame) {
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawStr(0, 24, title);
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 44, detail);
  uint8_t x = u8g2.getStrWidth(detail) + 2;
  for (uint8_t i = 0; i < frame % 4; i++) u8g2.drawBox(x + 4 * i, 42, 2, 2);
  u8g2.sendBuffer();
}

// Redraws the status screen 4 times a second, so it can animate. The panel is on
// when Hubitat's screen switch is on, and always during the first pairing, probe
// setup and maintenance mode. Until the first readings arrive it shows the join
// progress instead: the board can only tell whether it has joined, not what the
// hub is doing after that.
static void display_task(void *arg) {
  bool panelOn = true;
  for (uint32_t frame = 0;; frame++) {
    xSemaphoreTake(oledMutex, portMAX_DELAY);
    bool setup = setupActive;  // read under the mutex, so it can't draw over a prompt
    bool joining = pairing && !Zigbee.connected();
    bool want = relays[SCREEN].on || relays[MAINT].on || setup || joining;
    if (want != panelOn) {
      u8g2.setPowerSave(want ? 0 : 1);
      panelOn = want;
    }
    if (want && !setup) {
      Snapshot s = {};
      bool haveData = xQueuePeek(snapQ, &s, 0) == pdTRUE;
      if (joining)        drawMessage("Looking for hub", "Pair it from Hubitat", frame);
      else if (!haveData) drawMessage(pairing ? "Hub found" : "Starting", "Initializing", frame);
      else                drawStatus(s, frame);
    }
    xSemaphoreGive(oledMutex);
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// Safety checks. Runs in its own task, started before the Zigbee wait in setup(),
// so it keeps running when the hub is unreachable. It is the only task that
// switches relays: Hubitat's commands reach it through cmdQ, and every change
// goes through setRelay(), which also reports it to Hubitat.
static void safety_task(void *arg) {
  // Subscribe to the task watchdog. The core's sdkconfig sets a 5 s timeout and a
  // panic on expiry, so if this task stops feeding it, the board resets and the
  // relays fail off.
  if (esp_task_wdt_add(NULL) != ESP_OK) {
    log_e("safety: could not subscribe to the task watchdog");
  }

  enum { PURGE_IDLE, PURGE_GAP, PURGE_RUN } purge = PURGE_IDLE;
  uint32_t purgeAt = 0;             // when the current purge step started
  uint32_t pumpLastOn = millis();   // last time the big pump was seen running
  bool circPurge = false;           // circulation pump purge running
  uint32_t circPurgeAt = 0;         // when it started
  uint32_t circLastOn = millis() - purgeIdleMs() / 2;  // last time the circ pump ran
  uint32_t lastDump = 0;

  bool freeze = false;              // freeze protection active
  bool hot = false;                 // over-temperature active
  bool circWanted = false;          // what Hubitat last asked for the circ pump (off at boot)

  uint32_t toggles[5] = {};         // times of the last 5 "on" commands for the screen
  uint8_t toggleNext = 0, toggleCount = 0;

  for (;;) {
    esp_task_wdt_reset();

    // Each time the board (re)joins, tell Hubitat the real state of every relay. At
    // boot they're all off, but Hubitat still shows whatever it knew before.
    bool connected = Zigbee.connected();
    if (connected && !wasConnected) {
      for (uint8_t r = 0; r < (sizeof(relays)/sizeof(*relays)); r++) {
        setRelay(r, relays[r].on);
      }
    }
    wasConnected = connected;


    // Commands from Hubitat. Waiting here (at most 1 s) instead of sleeping means
    // a command is applied as soon as it arrives.
    RelayCmd c;
    if (xQueueReceive(cmdQ, &c, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (purge != PURGE_IDLE && c.relay != SCREEN) {
        log_i("purge: ended by a command");
        if (purge == PURGE_RUN) {
          setRelay(BIG_PUMP, false);
          delay(1000);  // let the pump stop before running the command
        }
        purge = PURGE_IDLE;
      }
      if (circPurge && c.relay != SCREEN) {
        log_i("circ purge: ended by a command");
        circPurge = false;
        if (!freeze) setRelay(CIRC_PUMP, circWanted);
      }
      // 5 "on" commands for the screen from Hubitat within 60 s: run probe setup
      if (c.relay == SCREEN && c.on) {
        uint32_t t = millis();
        toggles[toggleNext] = t;
        toggleNext = (toggleNext + 1) % 5;
        if (toggleCount < 5) toggleCount++;
        if (toggleCount == 5 && t - toggles[toggleNext] <= 60000) {
          log_i("Screen on 5 times in 60 s: probe setup requested");
          setupRequested = true;
          toggleCount = 0;
        }
      }
      bool maint = relays[MAINT].on;
      if (c.relay == CIRC_PUMP && !maint) circWanted = c.on;
      if (c.relay == MAINT) {
        if (c.on && !maint) {
          log_w("maintenance mode on: pumps and heater off until it's turned off");
          setRelay(HEATER, false);
          setRelay(BIG_PUMP, false);
          setRelay(CIRC_PUMP, false);
          circWanted = false;
        } else if (!c.on && maint) {
          log_w("maintenance mode off");
        }
        if (c.on != maint) saveMaintenance(c.on);
        setRelay(MAINT, c.on);
      } else if (maint && c.relay != SCREEN) {  // every pump and heater command ends here
        if (c.on) log_w("maintenance mode: %s stays off", relays[c.relay].name);
        setRelay(c.relay, false);    // put the attribute back and tell Hubitat
      } else if (freeze && c.relay == CIRC_PUMP && !c.on) {
        log_w("freeze protection: circ pump stays on");
        setRelay(CIRC_PUMP, true);   // put the attribute back and tell Hubitat
      } else if (hot && c.relay == BIG_PUMP && c.on) {
        log_w("over-temperature: big pump stays off");
        setRelay(BIG_PUMP, false);   // put the attribute back and tell Hubitat
      } else {
        setRelay(c.relay, c.on);
      }
    }

    uint32_t now = millis();
    bool maint = relays[MAINT].on;
    // Maintenance mode counts as running for the purges, so they don't start during
    // it, and the first one after it is a full interval later.
    if (relays[BIG_PUMP].on || maint) pumpLastOn = now;

    // Purge steps
    switch (purge) {
      case PURGE_IDLE:
        if (now - pumpLastOn >= purgeIdleMs()) {
          log_i("purge: heater off");
          setRelay(HEATER, false);
          purge = PURGE_GAP;
          purgeAt = now;
        }
        break;
      case PURGE_GAP:
        if (now - purgeAt >= PURGE_GAP_MS) {
          log_i("purge: big pump on");
          setRelay(BIG_PUMP, true);
          purge = PURGE_RUN;
          purgeAt = now;
        }
        break;
      case PURGE_RUN:
        if (now - purgeAt >= settingMs(S_PURGE_RUN_S)) {
          log_i("purge: big pump off");
          setRelay(BIG_PUMP, false);
          purge = PURGE_IDLE;
        }
        break;
    }

    // Circulation pump purge
    if (relays[CIRC_PUMP].on || maint) circLastOn = now;
    if (!circPurge && now - circLastOn >= purgeIdleMs()) {
      log_i("circ purge: circ pump on");
      setRelay(CIRC_PUMP, true);
      circPurge = true;
      circPurgeAt = now;
    } else if (circPurge && now - circPurgeAt >= settingMs(S_PURGE_RUN_S)) {
      log_i("circ purge: done");
      circPurge = false;
      if (!freeze) setRelay(CIRC_PUMP, circWanted);  // freeze protection keeps it on
    }

    // Freeze protection, from the outside probe. Before the first snapshot, fs is all
    // zero: the probe reads 0 °C, which turns freeze protection on until the first
    // reading arrives, and its last good read is at 0, so it goes stale after 5 min
    // of uptime.
    Snapshot fs = {};
    xQueuePeek(snapQ, &fs, 0);
    bool stale = now - fs.at[P_OUTSIDE] >= FREEZE_STALE_MS;
    float outside = fs.temp[P_OUTSIDE];  // last good reading
    bool wasFreeze = freeze;
    if (stale || outside < toC(setting(S_FREEZE_ON_F))) freeze = true;
    else if (outside > toC(setting(S_FREEZE_OFF_F))) freeze = false;
    if (freeze != wasFreeze) {
      if (stale) log_w("freeze protection on (no outside reading for 5 min)");
      else       log_i("freeze protection %s (outside temperature)", freeze ? "on" : "off");
      if (freeze && maint) log_w("freeze protection: maintenance mode, circ pump stays off");
      if (!freeze) setRelay(CIRC_PUMP, circWanted);  // back to what Hubitat last asked for
    }
    if (freeze && !maint && !relays[CIRC_PUMP].on) setRelay(CIRC_PUMP, true);

    // Over-temperature, from the water top probe
    bool topStale = now - fs.at[P_TOP] >= HOT_STALE_MS;
    float top = fs.temp[P_TOP];  // last good reading
    bool wasHot = hot;
    if (topStale || top >= toC(setting(S_HOT_ON_F))) hot = true;
    else if (top < toC(setting(S_HOT_OFF_F))) hot = false;
    if (hot != wasHot) {
      if (topStale) log_w("over-temperature on (no water top reading for 5 min)");
      else          log_i("over-temperature %s (water top temperature)", hot ? "on" : "off");
      if (hot && purge != PURGE_IDLE) {
        log_i("purge: ended by over-temperature");
        purge = PURGE_IDLE;
      }
    }
    if (hot && relays[BIG_PUMP].on) setRelay(BIG_PUMP, false);
    freezeActive = freeze;  // for the display
    hotActive = hot;

    if (now - lastDump >= 5000) {
      lastDump = now;
      Snapshot s;
      if (xQueuePeek(snapQ, &s, 0) == pdTRUE) {
        for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
          log_v("snap %s: %s %.2f°C, %lu ms old", probes[p].label,
                s.ok[p] ? "ok " : "bad", s.temp[p], (unsigned long)(now - s.at[p]));
        }
      } else {
        log_v("snap: no data yet");
      }
    }
  }
}

// The role -> probe address mapping, kept in flash (NVS) across reboots and uploads.
static void loadProbes() {
  Preferences prefs;
  prefs.begin("probes", true);
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    char key[4];
    snprintf(key, sizeof(key), "p%u", p);
    probes[p].addr = prefs.getULong64(key, 0);
    log_i("Stored %s -> 0x%llx", probes[p].label, probes[p].addr);
  }
  prefs.end();
}

static void saveProbes() {
  Preferences prefs;
  prefs.begin("probes", false);
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    char key[4];
    snprintf(key, sizeof(key), "p%u", p);
    prefs.putULong64(key, probes[p].addr);
  }
  prefs.end();
}

// A DS18B20 address ends in a CRC of its first 7 bytes. The bus search sometimes
// returns an address with a bit wrong (seen: 0x32... for 0xb2...), so ignore any
// address that doesn't check out.
static bool romValid(uint64_t addr) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < 7; i++) {
    uint8_t b = addr >> (8 * i);
    for (uint8_t k = 0; k < 8; k++) {
      bool mix = (crc ^ b) & 1;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      b >>= 1;
    }
  }
  return crc == (uint8_t)(addr >> 56);
}

// True if a probe on the bus isn't in the mapping. A missing probe doesn't count:
// it reads as bad, and the safety checks handle that.
static bool newProbeOnBus(OneWire32 &ds) {
  uint64_t found[8];
  uint8_t n = ds.search(found, sizeof(found)/sizeof(*found));
  for (uint8_t i = 0; i < n; i++) {
    if (!romValid(found[i])) {
      log_w("bus search: bad address 0x%llx ignored", found[i]);
      continue;
    }
    bool known = false;
    for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
      if (probes[p].addr == found[i]) known = true;
    }
    if (!known) {
      log_i("New probe 0x%llx on the bus: starting probe setup", found[i]);
      return true;
    }
  }
  return false;
}

// Read the mapped probes, update and publish the snapshot, and report to the hub
// when it's due (see "Temperature reports" near the top).
// The caller starts the conversion (ds.request() and the 750 ms wait).
static void readProbes(OneWire32 &ds, Snapshot &s) {
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    float t;
    s.ok[p] = probes[p].addr != 0 && ds.getTemp(probes[p].addr, t) == 0;
    if (s.ok[p]) {
      s.temp[p] = t;
      s.at[p] = millis();
      log_v("Probe %s: %.2f°C", probes[p].label, t);
      zbTemps[p]->setTemperature(t);
    } else {
      log_v("Probe %s: read error", probes[p].label);
    }
  }

  const uint8_t N = sizeof(probes) / sizeof(*probes);
  static float    sentTemp[N];   // value in each probe's last report
  static uint32_t sentAt[N];     // millis() of each probe's last report
  static bool     sent[N];       // reported since the last (re)join
  static bool wasConnected = false;
  bool connected = Zigbee.connected();
  if (connected && !wasConnected) {  // (re)joined: report every probe
    for (uint8_t p = 0; p < N; p++) sent[p] = false;
  }
  wasConnected = connected;
  if (!connected) {  // not joined yet: report once it is
    xQueueOverwrite(snapQ, &s);
    return;
  }

  uint32_t now = millis();
  float delta = setting(S_REPORT_DELTA_F) / 1.8f;  // °F difference -> °C
  uint32_t minMs = settingMs(S_REPORT_MIN_S), maxMs = settingMs(S_REPORT_MAX_S);
  for (uint8_t p = 0; p < N; p++) {
    if (!s.ok[p]) continue;
    uint32_t since = now - sentAt[p];
    // A small margin, so a probe that moved exactly the delta (in steps of
    // 1/16 °C) isn't missed by rounding
    bool changed = fabsf(s.temp[p] - sentTemp[p]) >= delta - 0.001f;
    bool beat = maxMs != 0 && since >= maxMs;
    if (!sent[p] || beat || (changed && since >= minMs)) {
      reportTemp(p);
      log_d("%s reported: %.2f°C", probes[p].label, s.temp[p]);
      sentTemp[p] = s.temp[p];
      sentAt[p] = now;
      sent[p] = true;
    }
  }

  xQueueOverwrite(snapQ, &s);  // publish this cycle's snapshot to all readers
}

static void temp_sensor_value_update(void *arg) {
  loadProbes();

  OneWire32 ds(D2);
  uint64_t addr[(sizeof(probes)/sizeof(*probes))];
  uint8_t found = ds.search(addr, (sizeof(probes)/sizeof(*probes)));
  log_i("Found %u DS18B20 sensor(s)", found);
  for (uint8_t i = 0; i < found; i++) {
    log_i("  %u: 0x%llx", i, addr[i]);
  }

  // No stored mapping (first boot, or after clearing it): ask which probe is which.
  bool empty = true;
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    if (probes[p].addr != 0) empty = false;
  }
  if (empty) setupRequested = true;

  Snapshot s = {};
  uint32_t lastSearch = millis();

  for (;;) {
    // Probe setup: requested (boot, 5 "on" commands for the screen), or a new probe
    // on the bus, checked once a minute.
    bool needSetup = setupRequested.exchange(false);
    if (!needSetup && millis() - lastSearch >= 60000) {
      lastSearch = millis();
      needSetup = newProbeOnBus(ds);
    }
    if (needSetup) {
      setupActive = true;  // the display task turns the panel on and stays out of the way
      setupProbes(ds, s);
      setupActive = false;
      for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
        log_i("Probe %s -> endpoint %u -> 0x%llx", probes[p].label, 10 + p, probes[p].addr);
      }
      lastSearch = millis();
    }

    ds.request();                    // start conversion on all sensors
    delay(750);

    readProbes(ds, s);

    delay(1000);
  }
}

static void showPrompt(const char *label) {
  log_i("Probe setup: warm, cool or unplug the %s probe", label);
  if (!displayOk) return;
  xSemaphoreTake(oledMutex, portMAX_DELAY);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 10, "Probe setup");
  u8g2.drawStr(0, 30, "Warm, cool or unplug:");
  u8g2.setFont(u8g2_font_helvB12_tf);
  u8g2.drawStr(0, 50, label);
  u8g2.sendBuffer();
  xSemaphoreGive(oledMutex);
}

// The setup screen: the prompt, then one line per probe found so far (up to 4):
// the last four hex digits of its serial number, its temperature, and its role once
// assigned.
static void showSetup(const char *label, const Candidate *c, const float *t, const bool *ok, uint8_t n) {
  if (!displayOk) return;
  char buf[24];
  xSemaphoreTake(oledMutex, portMAX_DELAY);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 8, "Warm, cool or unplug:");
  u8g2.setFont(u8g2_font_helvB10_tf);
  u8g2.drawStr(0, 21, label);
  u8g2.setFont(u8g2_font_6x10_tf);
  for (uint8_t i = 0; i < n && i < 4; i++) {
    unsigned id = (c[i].addr >> 8) & 0xFFFF;
    const char *role = c[i].role ? c[i].role : "";
    if (ok[i]) snprintf(buf, sizeof(buf), "%04X %5.1f\xb0 %s", id, toF(t[i]), role);
    else       snprintf(buf, sizeof(buf), "%04X   --   %s", id, role);
    u8g2.drawStr(0, 32 + i * 10, buf);
  }
  u8g2.sendBuffer();
  xSemaphoreGive(oledMutex);
}

// Search the bus once and add any new probes to c[]; returns the new count.
static uint8_t searchMore(OneWire32 &ds, Candidate *c, uint8_t n, uint8_t max) {
  uint64_t batch[8];
  uint8_t m = ds.search(batch, sizeof(batch)/sizeof(*batch));
  for (uint8_t j = 0; j < m; j++) {
    if (!romValid(batch[j])) continue;
    bool seen = false;
    for (uint8_t i = 0; i < n; i++) if (c[i].addr == batch[j]) seen = true;
    if (!seen && n < max) {
      c[n] = {batch[j], false, false, false, 0.0f, millis()};
      log_d("Probe setup: found 0x%llx", batch[j]);
      n++;
    }
  }
  return n;
}

static void setupProbes(OneWire32 &ds, Snapshot &s) {
  Candidate c[8];
  const uint8_t max = sizeof(c)/sizeof(*c);
  uint8_t n = 0;
  uint64_t assigned[sizeof(probes)/sizeof(*probes)] = {};
  float temps[sizeof(c)/sizeof(*c)];
  bool oks[sizeof(c)/sizeof(*c)];

  for (uint8_t role = 0; role < P_HEATER; role++) {
    for (uint8_t i = 0; i < n; i++) {
      c[i].haveBase = false;
      c[i].wasGone = false;
      c[i].lastOk = millis();
    }

    showPrompt(probes[role].label);
    bool done = false;
    while (!done) {
      n = searchMore(ds, c, n, max);

      ds.request();
      delay(750);
      readProbes(ds, s);

      log_d("Probe setup (%s):", probes[role].label);
      for (uint8_t i = 0; i < n; i++) {
        float t;
        bool ok = ds.getTemp(c[i].addr, t) == 0;
        oks[i] = ok;
        temps[i] = t;
        if (ok) {
          log_d("  0x%016llx  %6.2f°C  %6.1f°F%s", c[i].addr, t, toF(t),
                c[i].taken ? "  (assigned)" : "");
        } else {
          log_d("  0x%016llx  --%s", c[i].addr, c[i].taken ? "  (assigned)" : "");
        }

        if (c[i].taken || done) continue;
        if (ok) {
          if (c[i].wasGone || (c[i].haveBase && fabsf(t - c[i].base) > SETUP_DELTA_C)) {
            assigned[role] = c[i].addr;
            c[i].taken = true;
            done = true;
            log_i("Probe setup: %s -> 0x%llx", probes[role].label, c[i].addr);
          } else if (!c[i].haveBase) {
            c[i].base = t;
            c[i].haveBase = true;
          }
          c[i].lastOk = millis();
        } else if (millis() - c[i].lastOk >= SETUP_UNPLUG_MS) {
          c[i].wasGone = true;
        }
      }

      showSetup(probes[role].label, c, temps, oks, n);
    }
  }

  // A few more searches, so a heater probe the earlier ones missed still counts
  for (uint8_t k = 0; k < 3; k++) n = searchMore(ds, c, n, max);
  for (uint8_t i = 0; i < n; i++) {
    if (!c[i].taken) {
      assigned[P_HEATER] = c[i].addr;
      log_i("Probe setup: %s -> 0x%llx", probes[P_HEATER].label, c[i].addr);
      break;
    }
  }

  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    probes[p].addr = assigned[p];
  }
  saveProbes();
}

/********************* Arduino functions **************************/
void setup() {
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);   // enable RF switch (active low)
  pinMode(14, OUTPUT); digitalWrite(14, LOW);  // LOW = onboard ceramic antenna

  // Messages go through the core's log macros (log_e, log_w, log_i, log_d, log_v),
  // which print only up to the level set at build time (DebugLevel in the FQBN):
  //   error    failures the board can't recover from by itself
  //   warning  problems that were handled (a dropped command, a stale probe)
  //   info     events: relays, purge, safety checks, joins, probe setup steps
  //   debug    the probe list on every probe setup cycle
  //   verbose  every probe reading, and the snapshot every 5 s
  // setDebugOutput() sends them to the USB serial port.
  Serial.begin(115200);
  Serial.setDebugOutput(true);

  Wire.begin();  // D4 = SDA, D5 = SCL on the XIAO
  displayOk = u8g2.begin();
  if (!displayOk) {
    log_e("SH1106 not found - check wiring/address");
  }

  // Init button switch
  pinMode(button, INPUT_PULLUP);

  // Relays start off
  for (uint8_t r = 0; r < (sizeof(relays)/sizeof(*relays)); r++) {
    if (relays[r].pin == NO_PIN) continue;
    pinMode(relays[r].pin, OUTPUT);
    digitalWrite(relays[r].pin, LOW);
  }
  relays[MAINT].on = loadMaintenance();  // before the safety task starts
  if (relays[MAINT].on) log_w("maintenance mode on (kept from before the reboot)");
  loadSettings();                        // before the tasks start
  zbRelay1.onPowerOutletChange([](bool on) { onRelayChange(0, on); });
  zbRelay2.onPowerOutletChange([](bool on) { onRelayChange(1, on); });
  zbRelay3.onPowerOutletChange([](bool on) { onRelayChange(2, on); });
  zbRelay4.onPowerOutletChange([](bool on) { onRelayChange(3, on); });
  zbRelay5.onPowerOutletChange([](bool on) { onRelayChange(4, on); });

  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    zbTemps[p]->setManufacturerAndModel("Espressif", "ZigbeeTempSensor");
    zbTemps[p]->setMinMaxValue(-55, 125);  // DS18B20 measuring range, °C
    zbTemps[p]->setTolerance(0.5);         // DS18B20 accuracy, ±0.5 °C
    // Value the endpoint holds until its probe's first good read (not a real reading)
    zbTemps[p]->setDefaultValue(10.0);
  }

  // Add endpoints to Zigbee Core
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    Zigbee.addEndpoint(zbTemps[p]);
  }
  for (uint8_t r = 0; r < (sizeof(relays)/sizeof(*relays)); r++) {
    relays[r].ep->setManufacturerAndModel("Espressif", "ZigbeeTempSensor");
    Zigbee.addEndpoint(relays[r].ep);
  }
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    zbSettings[i]->setManufacturerAndModel("Espressif", "ZigbeeTempSensor");
    zbSettings[i]->addAnalogOutput();
    zbSettings[i]->onAnalogOutputChange(settingCallbacks[i]);
    Zigbee.addEndpoint(zbSettings[i]);
  }

  cmdQ = xQueueCreate(8, sizeof(RelayCmd));
  if (!cmdQ) { log_e("command queue alloc failed"); ESP.restart(); }

  log_i("Starting Zigbee...");
  // When all EPs are registered, start Zigbee in Router mode
  if (!Zigbee.begin(ZIGBEE_ROUTER)) {
    log_e("Zigbee failed to start! Rebooting...");
    ESP.restart();
  } else {
    log_i("Zigbee started successfully!");
  }
  // The endpoints hold the settings loaded from flash; they're reported to the hub
  // once the board joins (see handleSettings())
  for (uint8_t i = 0; i < N_SETTINGS; i++) setSettingAttr(i);

  // Every attribute the board reports needs a reporting entry (see
  // noAutoReporting()). Replace whatever is there, so the stack never reports by
  // itself, whatever an older driver configured.
  esp_zb_lock_acquire(portMAX_DELAY);
  for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
    noAutoReporting(10 + p, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, true);
  }
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    noAutoReporting(SETTINGS_EP + i, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, true);
  }
  esp_zb_lock_release();

  // One-slot mailbox for Snapshot; see the comment at struct Snapshot.
  snapQ = xQueueCreate(1, sizeof(Snapshot));
  if (!snapQ) { log_e("snapshot queue alloc failed"); ESP.restart(); }

  // A new board (never joined, or after a factory reset) waits for the join before
  // starting the tasks, so nothing touches the stack while it's being commissioned.
  // A board that has joined before starts them right away, so the safety checks run
  // even if the hub is down.
  bool firstJoin = esp_zb_bdb_is_factory_new();
  pairing = firstJoin;

  oledMutex = xSemaphoreCreateMutex();
  if (displayOk) xTaskCreate(display_task, "display", 4096, NULL, 5, NULL);

  if (!firstJoin) {
    xTaskCreate(temp_sensor_value_update, "temp_sensor_update", 4096, NULL, 10, NULL);
    xTaskCreate(safety_task, "safety", 4096, NULL, 11, &safetyTask);
  }

  log_i("Connecting to network");
  while (!Zigbee.connected()) {
    delay(100);
  }
  log_i("Connected to network");

  if (firstJoin) {
    xTaskCreate(temp_sensor_value_update, "temp_sensor_update", 4096, NULL, 10, NULL);
    xTaskCreate(safety_task, "safety", 4096, NULL, 11, &safetyTask);
  }

  // No setReporting() here: the stack's own temperature reporting isn't used (it
  // goes through the bindings; see noAutoReporting()). readProbes() sends every
  // report itself.
}


// Called by the library when Hubitat sends a command for an output, in the Zigbee
// task: the command is queued for the safety task. A change made from the safety
// task itself (through setState(), which nothing calls today) is applied directly.
static void onRelayChange(uint8_t r, bool on) {
  if (xTaskGetCurrentTaskHandle() == safetyTask) {
    setRelay(r, on);
  } else {
    RelayCmd c = {r, on};
    if (xQueueSend(cmdQ, &c, 0) != pdTRUE) {
      log_w("%s: command queue full, command dropped", relays[r].name);
    }
  }
}


void loop() {
  // Checking button for factory reset
  if (digitalRead(button) == LOW) {  // Push button pressed
    // Key debounce handling
    delay(100);
    int startTime = millis();
    while (digitalRead(button) == LOW) {
      delay(50);
      if ((millis() - startTime) > 3000) {
        // If key pressed for more than 3secs, factory reset Zigbee and reboot
        log_i("Resetting Zigbee to factory and rebooting in 1s.");
        delay(1000);
        Zigbee.factoryReset();
      }
    }
    for (uint8_t p = 0; p < (sizeof(probes)/sizeof(*probes)); p++) {
      reportTemp(p);
    }
  }
  handleSettings();
  delay(100);
}
