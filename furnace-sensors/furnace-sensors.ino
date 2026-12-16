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
 * Furnace air sensors for a Seeed XIAO ESP32-C6, running as a Zigbee router
 * paired with Hubitat (see hubitat_driver.groovy for the parent driver).
 *
 * Based on the hot-tub sketch in this repo.
 *
 * Reads three DHT11 temperature/humidity probes along the air path:
 *   return      before the humidifier
 *   humidified  after the humidifier, before the furnace/AC
 *   supply      after the furnace/AC
 * and computes, on the board, the dew point at each probe, the temperature
 * differences from the return and the humidified air to the supply, and the dew
 * point differences from the return to the humidified air (what the humidifier
 * adds) and to the supply. Every difference is downstream minus upstream: a
 * temperature difference is positive when heating and negative when cooling.
 *
 * Zigbee endpoints:
 *   10-12  Temperature Measurement + Relative Humidity, one per probe (return,
 *          humidified, supply)
 *   13-15  Temperature Measurement: dew point at each probe
 *   16     Temperature Measurement: supply - return temperature
 *   17     Temperature Measurement: supply - humidified temperature
 *   18     Temperature Measurement: humidified - return dew point
 *   19     Temperature Measurement: supply - return dew point
 *   20-25  Analog Output, one per entry in settings[] (written by the hub)
 * The differences are differences (°C here, °F = °C x 1.8 in the driver, no +32).
 * A value the board can't compute (no good reading from a probe it needs) is
 * reported as the cluster's "invalid" value: 0x8000 for a temperature, 0xFFFF
 * for a humidity.
 *
 * Everything the board sends goes straight to the hub (coordinator 0x0000,
 * endpoint 1), so nothing depends on bindings, and nothing needs configuring again
 * after a power loss or a Zigbee network rebuild (as in the hot tub).
 *
 * Wiring (see README.md):
 *   D0-D2  the three probes' DATA, in any order, each with a 4.7k pull-up to 3V3.
 *          Which probe is on which pin is a setting (S_PROBE_ORDER), set from
 *          Hubitat, so the wiring doesn't have to match anything.
 *   3V3    probe VCC, GND probe GND
 *   BOOT   short press: report everything now;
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
#include "driver/gpio.h"

#include <atomic>

#include <Preferences.h>

uint8_t button = BOOT_PIN;

// Settings Hubitat can change, one Analog Output endpoint each (settings[i] ->
// endpoint 20 + i), kept in flash (NVS) so the board keeps them across reboots and
// power loss. They're in the units the hub uses. Every value is rounded to its step
// and clamped to its range when it's loaded or written, whatever the hub sends, and
// the board reports each value it applies back to the hub. The sensor task reads
// them while loop() writes them, hence the atomics.
// Keep the order in sync with SETTINGS in hubitat_driver.groovy.
struct Setting {
  const char *key;  // NVS key, at most 15 characters
  float min, max, step, def;
  std::atomic<float> value;
};
Setting settings[] = {
  {"readS",      2,   600,  1,   10,  10},   // read the probes every (s)
  {"reportDF",   0.1, 10,   0.1, 0.5, 0.5},  // report a temperature that changed this much (°F)
  {"reportDH",   0.1, 20,   0.1, 1,   1},    // report a humidity that changed this much (%RH)
  {"reportMinS", 0,   600,  1,   30,  30},   // at most this often per value (s, 0 = every reading)
  {"reportMaxS", 0,   3600, 1,   300, 300},  // and at least this often (s, 0 = never)
  {"probeOrder", 12,  210,  1,   12,  12},   // which pin each probe is on (see roleMap())
};
enum : uint8_t { S_READ_S, S_REPORT_DELTA_F, S_REPORT_DELTA_RH, S_REPORT_MIN_S, S_REPORT_MAX_S, S_PROBE_ORDER };
const uint8_t N_SETTINGS = sizeof(settings) / sizeof(*settings);
const uint8_t SETTINGS_EP = 20;  // endpoint of settings[0]

// The probes, one per data pin: probes[i] is on Di. The readings are kept per pin,
// and S_PROBE_ORDER says which pin each role (return, humidified, supply) is on, so
// changing it from Hubitat takes effect at the next computation, with no failed
// readings in between. DHT11 and DHT22 (AM2302/AM2301) frames differ, so each pin
// says which one is on it: change it here if a probe turns out to be a DHT22.
enum DhtType : uint8_t { DHT11, DHT22 };

struct Probe {
  const char *name;  // the pin, for the log
  uint8_t pin;
  DhtType type;
  float tempC, rh;   // last good reading
  uint32_t at;       // millis() of the last good reading, 0 = none yet
  uint32_t fails;    // failed reads since boot (after the retry)
};
Probe probes[] = {
  {"D0", D0, DHT11},
  {"D1", D1, DHT11},
  {"D2", D2, DHT11},
};
const uint8_t N_PROBES = sizeof(probes) / sizeof(*probes);

// The roles, in endpoint order: role r reports on endpoint 10 + r.
enum : uint8_t { R_RETURN, R_HUMID, R_SUPPLY };
const char *const ROLE_NAMES[] = {"return", "humidified", "supply"};
static_assert(sizeof(ROLE_NAMES) / sizeof(*ROLE_NAMES) == N_PROBES, "one role per probe");

// A DHT needs 1 s after power-up before the first read, and at least 1 s (2 s to
// be safe) between reads. Each read returns the measurement the sensor took after
// the previous read, so a reading is one read interval old.
const uint32_t DHT_POWER_UP_MS = 2000;
const uint32_t DHT_MIN_GAP_MS  = 2000;

// A probe with no good reading for this long (or since boot) is failed: the board
// logs an error, and every value that depends on it is reported as invalid, which
// the driver logs as an error too while the children keep their last values.
// 3 read intervals, at least 60 s.
const uint32_t STALE_MIN_MS = 60000;

enum DhtResult : uint8_t { DHT_OK, DHT_LINE_LOW, DHT_NO_RESPONSE, DHT_TIMEOUT, DHT_CHECKSUM, DHT_RANGE };
const char *const DHT_RESULT_NAMES[] = {
  "ok", "data line held low (no pull-up, or shorted to GND)", "no response (unplugged, or no power)",
  "timed out in the middle of the frame", "bad checksum", "reading out of range",
};

// Everything the board reports, one entry per attribute. A probe's endpoint has
// two (temperature and humidity); every other endpoint has one temperature.
// State: ST_OK has a value; ST_UNKNOWN has nothing yet (just booted), and isn't
// reported; ST_FAILED is reported as the invalid value. The order of the states
// matters: a value computed from several probes takes the worst of theirs.
enum ChannelState : uint8_t { ST_OK, ST_UNKNOWN, ST_FAILED };

struct Channel {
  const char *name;  // for the log
  uint8_t ep;
  bool humidity;     // Relative Humidity (0x0405) instead of Temperature Measurement (0x0402)
  // Only the sensor task touches these
  ChannelState state;
  float value;       // °C or %RH
  bool sent;         // reported since the last (re)join
  ChannelState sentState;
  float sentValue;
  uint32_t sentAt;   // millis() of the last report
};
Channel channels[] = {
  {"return temperature",           10, false},
  {"return humidity",              10, true},
  {"humidified temperature",       11, false},
  {"humidified humidity",          11, true},
  {"supply temperature",           12, false},
  {"supply humidity",              12, true},
  {"return dew point",             13, false},
  {"humidified dew point",         14, false},
  {"supply dew point",             15, false},
  {"supply - return temperature",     16, false},
  {"supply - humidified temperature", 17, false},
  {"humidified - return dew point",   18, false},
  {"supply - return dew point",       19, false},
};
enum : uint8_t {  // indices into channels[]
  C_RETURN_T, C_RETURN_RH, C_HUMID_T, C_HUMID_RH, C_SUPPLY_T, C_SUPPLY_RH,
  C_RETURN_DEW, C_HUMID_DEW, C_SUPPLY_DEW,
  C_DT_RETURN, C_DT_HUMID, C_DDEW_HUMID, C_DDEW_SUPPLY,
};
const uint8_t N_CHANNELS = sizeof(channels) / sizeof(*channels);

// One Zigbee endpoint for each of 10-19: the probes' endpoints also have the
// humidity cluster (added in setup()).
ZigbeeTempSensor zbT10(10), zbT11(11), zbT12(12), zbT13(13), zbT14(14),
                 zbT15(15), zbT16(16), zbT17(17), zbT18(18), zbT19(19);
ZigbeeTempSensor *zbTemps[] = {&zbT10, &zbT11, &zbT12, &zbT13, &zbT14,
                               &zbT15, &zbT16, &zbT17, &zbT18, &zbT19};
const uint8_t FIRST_EP = 10;
const uint8_t N_TEMP_EPS = sizeof(zbTemps) / sizeof(*zbTemps);

// One Analog Output endpoint per setting: settings[i] -> endpoint 20 + i
ZigbeeAnalog zbSet20(20), zbSet21(21), zbSet22(22), zbSet23(23), zbSet24(24), zbSet25(25);
ZigbeeAnalog *zbSettings[] = {&zbSet20, &zbSet21, &zbSet22, &zbSet23, &zbSet24, &zbSet25};
static_assert(sizeof(zbSettings) / sizeof(*zbSettings) == N_SETTINGS,
              "need one Zigbee endpoint per setting");

// Writes from Hubitat arrive in the Zigbee task. The callbacks only keep the value
// and set a bit; loop() applies them (clamping, flash, reporting back), so nothing
// slow or that takes the Zigbee lock runs in the Zigbee task.
std::atomic<float>    settingWrites[N_SETTINGS];
std::atomic<uint32_t> settingsWritten{0};  // bit i: settings[i] was written

// Set by a short press of BOOT: the sensor task reports everything it has.
std::atomic<bool> reportAllRequested{false};

// (Functions go below the structs and globals: Arduino puts its generated
// prototypes right before the sketch's first function, and they use these types.)
static float setting(uint8_t i) { return settings[i].value; }
static uint32_t settingMs(uint8_t i) { return (uint32_t)(setting(i) * 1000); }  // a setting in s

// S_PROBE_ORDER: the pin numbers of the return, humidified and supply probes, as
// the digits of one number, so 12 (012) is return on D0, humidified on D1 and
// supply on D2, and 201 is return on D2, humidified on D0 and supply on D1. Only
// the six orders that use each of D0-D2 once are valid; the hub offers just those.
static bool validOrder(float v) {
  if (isnan(v)) return false;
  long code = lroundf(v);
  if (fabsf(v - code) > 0.01f || code < 0 || code > 210) return false;
  int a = code / 100, b = code / 10 % 10, c = code % 10;
  return a <= 2 && b <= 2 && c <= 2 && a != b && a != c && b != c;
}

// probes[] index (the pin number) of each role, from S_PROBE_ORDER
static void roleMap(uint8_t map[]) {
  long code = lroundf(setting(S_PROBE_ORDER));
  map[R_RETURN] = code / 100;
  map[R_HUMID]  = code / 10 % 10;
  map[R_SUPPLY] = code % 10;
}

// The role of the probe on pin index i, for the log
static const char *pinRole(uint8_t i) {
  uint8_t map[N_PROBES];
  roleMap(map);
  for (uint8_t r = 0; r < N_PROBES; r++) if (map[r] == i) return ROLE_NAMES[r];
  return "?";
}

static void logProbeOrder() {
  uint8_t map[N_PROBES];
  roleMap(map);
  log_i("Probes: return on %s, humidified on %s, supply on %s",
        probes[map[R_RETURN]].name, probes[map[R_HUMID]].name, probes[map[R_SUPPLY]].name);
}

template <uint8_t I> void onSettingWrite(float v) {
  settingWrites[I] = v;
  settingsWritten |= 1u << I;
}
void (*const settingCallbacks[])(float) = {
  onSettingWrite<0>, onSettingWrite<1>, onSettingWrite<2>, onSettingWrite<3>, onSettingWrite<4>,
  onSettingWrite<5>,
};
static_assert(sizeof(settingCallbacks) / sizeof(*settingCallbacks) == N_SETTINGS,
              "need one callback per setting");

/************************ Reporting *****************************/
// The stack only sends a Report Attributes command for an attribute that has an
// entry in its reporting table (the one Configure Reporting fills in); for any
// other attribute, esp_zb_zcl_report_attr_cmd_req() fails an assertion and the
// board reboots. This makes sure the entry exists, with no periodic reports (a
// maximum interval of 0) and a reportable change so large it's never reached
// (every byte 0x7F: about 326 °C for a temperature, 326 % for a humidity, 3.4e38
// for a float), so the stack never reports anything by itself: every report comes
// from reportToHub(). Call it with the Zigbee lock held. With overwrite, it
// replaces an existing entry (at boot, to undo whatever was configured before).
// Returns whether the entry is there. (Same as in the hot tub.)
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
// current value, straight to the hub (coordinator 0x0000, endpoint 1), so nothing
// depends on the binding table. No default response is asked for: the hub would
// send one for every report, doubling the traffic, and the APS layer already
// acknowledges it. (Same as in the hot tub.)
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

static uint16_t channelCluster(const Channel &c) {
  return c.humidity ? ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT : ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT;
}

// Both clusters' measured value is attribute 0x0000
static uint16_t channelAttr(const Channel &c) {
  return c.humidity ? (uint16_t)ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID
                    : (uint16_t)ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID;
}

// Put a channel's value in its endpoint's attribute (in 0.01 units), or the
// invalid value if it has none: 0x8000 for a temperature, 0xFFFF for a humidity.
// The attribute is set directly, not through setTemperature()/setHumidity(), so the
// invalid values can be set too.
static void setChannelAttr(const Channel &c, bool valid) {
  esp_zb_lock_acquire(portMAX_DELAY);
  if (c.humidity) {
    uint16_t v = valid ? (uint16_t)constrain(lroundf(c.value * 100), 0, 10000) : 0xFFFF;
    esp_zb_zcl_set_attribute_val(c.ep, channelCluster(c), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, channelAttr(c), &v, false);
  } else {
    int16_t v = valid ? (int16_t)constrain(lroundf(c.value * 100), -27315, 32767) : (int16_t)0x8000;
    esp_zb_zcl_set_attribute_val(c.ep, channelCluster(c), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, channelAttr(c), &v, false);
  }
  esp_zb_lock_release();
}

/************************ Settings *****************************/
// v rounded and clamped for settings[i]. A value that isn't a number (NaN) gets
// the default. An invalid probe order keeps the current one (the default when
// loading, since that's where every value starts).
static float clampSetting(uint8_t i, float v) {
  if (i == S_PROBE_ORDER) return validOrder(v) ? roundf(v) : setting(i);
  const Setting &s = settings[i];
  if (isnan(v)) v = s.def;
  float k = roundf(1.0f / s.step);  // 10 for 0.1, so 0.3 rounds to the float nearest 0.3
  v = roundf(v * k) / k;
  return constrain(v, s.min, s.max);
}

// Load the settings from flash. Called in setup(), before the sensor task starts.
static void loadSettings() {
  Preferences prefs;
  prefs.begin("settings", false);  // read-write: creates the namespace on first boot
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    float v = prefs.isKey(settings[i].key) ? prefs.getFloat(settings[i].key) : settings[i].def;
    settings[i].value = clampSetting(i, v);
    log_i("Setting %s = %g", settings[i].key, setting(i));
  }
  prefs.end();
  logProbeOrder();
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
// ends up with the board's value).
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
    if (i == S_PROBE_ORDER) logProbeOrder();
  }
  publishSetting(i);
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

/************************ DHT probes *****************************/
// How long (µs) the line stays at level, or -1 if it's still there after
// timeoutUs. Uses the GPIO driver directly: digitalRead() also looks the pin up in
// the peripheral manager on every call.
static int32_t levelTime(uint8_t pin, int level, uint32_t timeoutUs) {
  uint32_t start = micros();
  for (;;) {
    uint32_t t = micros() - start;
    if (gpio_get_level((gpio_num_t)pin) != level) return t;
    if (t > timeoutUs) return -1;
  }
}

// Read one DHT. The pin is open drain (set up in setup()): writing HIGH releases
// the line, and the external pull-up takes it high.
//
// The bits are timed without turning interrupts off, so the radio's interrupts
// keep running; the sensor task's priority (above the Zigbee task's) keeps other
// tasks from cutting in. An interrupt in the middle of a bit can still garble
// it: the checksum catches that, and the caller retries.
//
// The protocol: the host pulls the line low (at least 18 ms for a DHT11, 1 ms for
// a DHT22) and releases it; the sensor answers with 80 µs low and 80 µs high, then
// sends 40 bits, each a 50 µs low followed by a high of about 26 µs (0) or 70 µs
// (1). A bit is a 1 if its high is longer than its low (as Adafruit's library
// does it). The 5th byte is the sum of the other four.
static DhtResult dhtRead(const Probe &p, float &tempC, float &rh) {
  if (gpio_get_level((gpio_num_t)p.pin) == 0) return DHT_LINE_LOW;  // idle line must be high

  gpio_set_level((gpio_num_t)p.pin, 0);  // start signal
  if (p.type == DHT11) delay(20);
  else                 delayMicroseconds(1100);
  gpio_set_level((gpio_num_t)p.pin, 1);  // release

  if (levelTime(p.pin, 0, 100) < 0) return DHT_LINE_LOW;       // wait for the pull-up to take it high
  if (levelTime(p.pin, 1, 200) < 0) return DHT_NO_RESPONSE;    // sensor pulls low 20-40 µs later
  if (levelTime(p.pin, 0, 200) < 0 || levelTime(p.pin, 1, 200) < 0) return DHT_TIMEOUT;  // 80 µs low, 80 µs high

  uint8_t d[5] = {};
  for (uint8_t i = 0; i < 40; i++) {
    int32_t lo = levelTime(p.pin, 0, 200);
    int32_t hi = levelTime(p.pin, 1, 200);
    if (lo < 0 || hi < 0) return DHT_TIMEOUT;
    d[i / 8] = (d[i / 8] << 1) | (hi > lo ? 1 : 0);
  }
  log_v("%s: %02x %02x %02x %02x %02x", p.name, d[0], d[1], d[2], d[3], d[4]);
  if (d[4] != (uint8_t)(d[0] + d[1] + d[2] + d[3])) return DHT_CHECKSUM;

  if (p.type == DHT11) {
    // Whole %RH and °C in bytes 0 and 2; newer DHT11s put tenths in bytes 1 and 3,
    // with bit 7 of byte 3 for below zero. Tenths above 9 mean it's really a DHT22
    // (whose frame can otherwise decode to plausible numbers).
    if (d[1] > 9 || (d[3] & 0x7F) > 9) return DHT_RANGE;
    rh = d[0] + d[1] * 0.1f;
    tempC = d[2] + (d[3] & 0x7F) * 0.1f;
    if (d[3] & 0x80) tempC = -tempC;
  } else {
    // Tenths of %RH and of °C, 16 bits each, bit 15 of the temperature for below zero
    rh = ((d[0] << 8) | d[1]) * 0.1f;
    tempC = (((d[2] & 0x7F) << 8) | d[3]) * 0.1f;
    if (d[2] & 0x80) tempC = -tempC;
  }
  // An all-zero frame passes the checksum (and is what a stuck sensor sends). A low
  // humidity is fine on its own: the supply air is very dry while heating, below
  // what a DHT11 can resolve, and it may well read 0 there.
  if ((d[0] | d[1] | d[2] | d[3]) == 0) return DHT_RANGE;
  if (rh > 105 || tempC < -40 || tempC > 100) return DHT_RANGE;
  rh = min(rh, 100.0f);
  return DHT_OK;
}

// Read every probe; retry the failed ones once, DHT_MIN_GAP_MS later. Returns
// whether it retried (the next read then waits DHT_MIN_GAP_MS too).
static bool readProbes() {
  DhtResult r[N_PROBES];
  bool anyFailed = false;
  for (uint8_t i = 0; i < N_PROBES; i++) {
    float t, h;
    r[i] = dhtRead(probes[i], t, h);
    if (r[i] == DHT_OK) {
      probes[i].tempC = t;
      probes[i].rh = h;
      probes[i].at = millis();
      log_d("%s (%s): %.1f°C %.1f%%", probes[i].name, pinRole(i), t, h);
    } else {
      anyFailed = true;
      log_d("%s (%s): %s, retrying", probes[i].name, pinRole(i), DHT_RESULT_NAMES[r[i]]);
    }
  }
  if (!anyFailed) return false;

  delay(DHT_MIN_GAP_MS);
  for (uint8_t i = 0; i < N_PROBES; i++) {
    if (r[i] == DHT_OK) continue;
    float t, h;
    DhtResult again = dhtRead(probes[i], t, h);
    if (again == DHT_OK) {
      probes[i].tempC = t;
      probes[i].rh = h;
      probes[i].at = millis();
      log_d("%s (%s): %.1f°C %.1f%% (retry)", probes[i].name, pinRole(i), t, h);
    } else {
      probes[i].fails++;
      log_w("%s (%s): %s (%lu failed reads since boot)", probes[i].name, pinRole(i),
            DHT_RESULT_NAMES[again], (unsigned long)probes[i].fails);
    }
  }
  return true;
}

static uint32_t staleMs() {
  return max(STALE_MIN_MS, 3 * settingMs(S_READ_S));
}

static ChannelState probeState(const Probe &p, uint32_t now) {
  if (p.at != 0 && now - p.at < staleMs()) return ST_OK;
  return (p.at != 0 || now >= staleMs()) ? ST_FAILED : ST_UNKNOWN;
}

// Dew point (°C) from the temperature (°C) and relative humidity (%), with the
// Magnus formula and Sonntag's (1990) constants over water. With a DHT11's ±5 %RH,
// it's good to about ±1.5 °C at 50 %RH.
static float dewPointC(float tempC, float rh) {
  const float a = 17.62f, b = 243.12f;
  rh = max(rh, 1.0f);  // ln(0) is -inf; at 1 %RH it's already meaningless (see README)
  float g = logf(rh / 100.0f) + a * tempC / (b + tempC);
  return b * g / (a - g);
}

static void setChannel(uint8_t c, ChannelState s, float v) {
  channels[c].state = s;
  if (s == ST_OK) channels[c].value = v;
}

// Compute every channel from the probes' last good readings, and put the values in
// the attributes (so a Refresh from the hub reads them). Each role takes the
// readings of the pin S_PROBE_ORDER puts it on.
static void computeChannels(uint32_t now) {
  ChannelState pinState[N_PROBES];
  for (uint8_t i = 0; i < N_PROBES; i++) {
    const Probe &p = probes[i];
    pinState[i] = probeState(p, now);
    static ChannelState was[N_PROBES] = {ST_UNKNOWN, ST_UNKNOWN, ST_UNKNOWN};
    if (pinState[i] != was[i]) {
      if (pinState[i] == ST_FAILED) {
        log_e("%s (%s) probe: no good reading for %lu s (%s), its values are invalid until it reads again",
              p.name, pinRole(i), (unsigned long)(staleMs() / 1000),
              p.at ? "since the last one" : "since boot");
      } else if (pinState[i] == ST_OK && was[i] == ST_FAILED) {
        log_i("%s (%s) probe: reading again", p.name, pinRole(i));
      }
      was[i] = pinState[i];
    }
  }

  uint8_t map[N_PROBES];
  roleMap(map);
  ChannelState ps[N_PROBES];  // per role from here on
  float t[N_PROBES], dew[N_PROBES];
  for (uint8_t r = 0; r < N_PROBES; r++) {
    const Probe &p = probes[map[r]];
    ps[r] = pinState[map[r]];
    t[r] = p.tempC;
    dew[r] = (ps[r] == ST_OK) ? dewPointC(p.tempC, p.rh) : NAN;
    setChannel(C_RETURN_T + 2 * r, ps[r], p.tempC);
    setChannel(C_RETURN_RH + 2 * r, ps[r], p.rh);
    setChannel(C_RETURN_DEW + r, ps[r], dew[r]);
  }
  ChannelState sr = max(ps[R_SUPPLY], ps[R_RETURN]);  // worst of the two
  ChannelState sh = max(ps[R_SUPPLY], ps[R_HUMID]);
  ChannelState hr = max(ps[R_HUMID], ps[R_RETURN]);
  setChannel(C_DT_RETURN,   sr, t[R_SUPPLY] - t[R_RETURN]);
  setChannel(C_DT_HUMID,    sh, t[R_SUPPLY] - t[R_HUMID]);
  setChannel(C_DDEW_HUMID,  hr, dew[R_HUMID] - dew[R_RETURN]);   // what the humidifier adds
  setChannel(C_DDEW_SUPPLY, sr, dew[R_SUPPLY] - dew[R_RETURN]);

  for (uint8_t c = 0; c < N_CHANNELS; c++) {
    if (channels[c].state != ST_UNKNOWN) setChannelAttr(channels[c], channels[c].state == ST_OK);
  }
}

// Report what's due. Each channel is reported on its own: when its value has moved
// the report delta (S_REPORT_DELTA_F for temperatures, S_REPORT_DELTA_RH for
// humidity) since its last report, at most once every S_REPORT_MIN_S. A change held
// back by that limit is sent with the current value once the limit is up, unless
// the value has come back within the delta of what was last sent. A channel that
// hasn't been reported for S_REPORT_MAX_S is reported anyway (a heartbeat; 0 turns
// it off). A channel that fails or comes back is reported right away, and every
// channel is reported when the board (re)joins. Nothing is reported before the
// first reading (or before a probe is declared failed).
static void reportChannels(uint32_t now) {
  float deltaC = setting(S_REPORT_DELTA_F) / 1.8f;  // °F difference -> °C
  float deltaRH = setting(S_REPORT_DELTA_RH);
  uint32_t minMs = settingMs(S_REPORT_MIN_S), maxMs = settingMs(S_REPORT_MAX_S);
  for (uint8_t i = 0; i < N_CHANNELS; i++) {
    Channel &c = channels[i];
    if (c.state == ST_UNKNOWN) continue;
    uint32_t since = now - c.sentAt;
    // A small margin, so a value that moved exactly the delta isn't missed by rounding
    float delta = c.humidity ? deltaRH : deltaC;
    bool changed = c.state == ST_OK && fabsf(c.value - c.sentValue) >= delta - 0.001f;
    bool due = !c.sent || c.state != c.sentState || (maxMs != 0 && since >= maxMs) ||
               (changed && since >= minMs);
    if (!due) continue;
    reportToHub(c.ep, channelCluster(c), channelAttr(c));
    if (c.state == ST_OK) log_d("%s reported: %.2f", c.name, c.value);
    else               log_d("%s reported: invalid", c.name);
    if (c.sent && c.state != c.sentState) {
      if (c.state == ST_FAILED) log_d("%s: reported as invalid", c.name);
      else                      log_d("%s: back (%.2f)", c.name, c.value);
    }
    c.sent = true;
    c.sentState = c.state;
    c.sentValue = c.value;
    c.sentAt = now;
  }
}

// Reads the probes every S_READ_S, and reports what's due every 100 ms (so a
// change held back by S_REPORT_MIN_S goes out when its time is up, not at the
// next read).
static void sensor_task(void *arg) {
  delay(DHT_POWER_UP_MS);
  uint32_t lastStart = 0, lastEnd = 0;
  bool first = true, retried = false, wasConnected = false;
  for (;;) {
    uint32_t now = millis();
    bool due = first || (now - lastStart >= settingMs(S_READ_S) &&
                         (!retried || now - lastEnd >= DHT_MIN_GAP_MS));
    if (due) {
      first = false;
      lastStart = now;
      retried = readProbes();
      lastEnd = millis();
      computeChannels(lastEnd);
    }

    bool connected = Zigbee.connected();
    if ((connected && !wasConnected) || reportAllRequested.exchange(false)) {
      for (uint8_t i = 0; i < N_CHANNELS; i++) channels[i].sent = false;  // report everything
    }
    wasConnected = connected;
    if (connected) reportChannels(millis());

    delay(100);
  }
}

/********************* Arduino functions **************************/
void setup() {
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);   // enable RF switch (active low)
  pinMode(14, OUTPUT); digitalWrite(14, LOW);  // LOW = onboard ceramic antenna

  // Messages go through the core's log macros, which print only up to the level
  // set at build time (DebugLevel in the FQBN):
  //   error    a probe failed (no good reading for 3 read intervals), and
  //            failures the board can't recover from by itself
  //   warning  failed probe reads (after the retry)
  //   info     joins, settings, a failed probe reading again
  //   debug    every reading, retry and report
  //   verbose  the raw DHT frames
  Serial.begin(115200);
  Serial.setDebugOutput(true);

  pinMode(button, INPUT_PULLUP);

  // Probe data lines: open drain, released (high through the external pull-ups).
  // No internal pull-up, so a missing external one shows up as "data line held
  // low" instead of flaky reads.
  for (uint8_t i = 0; i < N_PROBES; i++) {
    pinMode(probes[i].pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(probes[i].pin, HIGH);
  }

  loadSettings();  // before the sensor task starts

  for (uint8_t e = 0; e < N_TEMP_EPS; e++) {
    zbTemps[e]->setManufacturerAndModel("Espressif", "ZigbeeTempSensor");
    if (e < N_PROBES) {
      zbTemps[e]->setMinMaxValue(-40, 80);
      zbTemps[e]->setTolerance(2);          // DHT11: ±2 °C
      zbTemps[e]->addHumiditySensor(0, 100, 5);  // DHT11: ±5 %RH
    } else {
      zbTemps[e]->setMinMaxValue(-100, 100);  // dew points and differences
    }
    Zigbee.addEndpoint(zbTemps[e]);
  }
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    zbSettings[i]->setManufacturerAndModel("Espressif", "ZigbeeTempSensor");
    zbSettings[i]->addAnalogOutput();
    zbSettings[i]->onAnalogOutputChange(settingCallbacks[i]);
    Zigbee.addEndpoint(zbSettings[i]);
  }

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
  // No reading yet: the measured values hold the invalid value until the first one
  for (uint8_t c = 0; c < N_CHANNELS; c++) setChannelAttr(channels[c], false);

  // Every attribute the board reports needs a reporting entry (see
  // noAutoReporting()). Replace whatever is there, so the stack never reports by
  // itself.
  esp_zb_lock_acquire(portMAX_DELAY);
  for (uint8_t c = 0; c < N_CHANNELS; c++) {
    noAutoReporting(channels[c].ep, channelCluster(channels[c]), channelAttr(channels[c]), true);
  }
  for (uint8_t i = 0; i < N_SETTINGS; i++) {
    noAutoReporting(SETTINGS_EP + i, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, true);
  }
  esp_zb_lock_release();

  // A new board (never joined, or after a factory reset) waits for the join before
  // starting the sensor task, so nothing touches the stack while it's being
  // commissioned (as in the hot tub). A board that has joined before starts it
  // right away. Priority 10, above the Zigbee task (5), for the DHT timing.
  bool firstJoin = esp_zb_bdb_is_factory_new();
  if (!firstJoin) xTaskCreate(sensor_task, "sensors", 4096, NULL, 10, NULL);

  log_i("Connecting to network");
  while (!Zigbee.connected()) {
    delay(100);
  }
  log_i("Connected to network");

  if (firstJoin) xTaskCreate(sensor_task, "sensors", 4096, NULL, 10, NULL);
}

void loop() {
  // Checking button for factory reset
  if (digitalRead(button) == LOW) {  // Push button pressed
    // Key debounce handling
    delay(100);
    uint32_t startTime = millis();
    while (digitalRead(button) == LOW) {
      delay(50);
      if ((millis() - startTime) > 3000) {
        // If key pressed for more than 3secs, factory reset Zigbee and reboot
        log_i("Resetting Zigbee to factory and rebooting in 1s.");
        delay(1000);
        Zigbee.factoryReset();
      }
    }
    reportAllRequested = true;
  }
  handleSettings();
  delay(100);
}
