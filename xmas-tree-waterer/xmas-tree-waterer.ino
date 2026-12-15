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
 * Christmas tree stand water level sensor and refill pump for a Seeed XIAO
 * ESP32-C6, running as a Zigbee router paired with Hubitat (see
 * hubitat_driver.groovy for the parent driver).
 *
 * Based on the hot-tub sketch in this repo.
 *
 * Probes: six level probes and a top (cutoff) probe, solid 22 AWG wires clamped by
 * their insulation in a ground bus bar, with the bare tips sticking out. The bar
 * itself is the common. A probe reads wet when water connects its tip to the bar.
 * The level is the number of wet level probes, 0-6: there is no mapping from pins
 * to heights.
 *
 * Zigbee endpoints:
 *   10  Analog Input: water level, 0-6
 *   11  On/Off: pump. On means "refill": the board reads the probes first, and
 *       only starts the pump if the level is below the maximum level and the
 *       lockout is off; then it runs the pump until the level reaches the maximum
 *       and turns it off itself.
 *   12  On/Off: lockout. The board turns it on after a fault (see fault()), and
 *       the pump can't run until Hubitat turns it off. Hubitat can also turn it
 *       on. Kept in flash, so a reboot doesn't clear it.
 *   13-17  Analog Output: settings, written by Hubitat from the driver's
 *       preferences, and kept in flash (see settings[]): maximum level, refill
 *       time limit, rise timeout, and the reading intervals.
 *   18  On/Off: read now. An On command from Hubitat (the driver's Refresh) makes
 *       the board read the probes and report the level, like a short press of
 *       BOOT; the board then puts the attribute back to off.
 *   19  Temperature Measurement: the ESP32-C6's own (die) temperature, reported
 *       with every reading taken while the pump is off. It runs a few degrees
 *       above the air in the box. Mostly there so the device has a standard
 *       attribute that apps like Watchtower can pick it by.
 *
 * Wiring (see the interlock schematic):
 *   D0-D5  level probes L1 (lowest) to L6, each with 470k to GND
 *   D6     top probe sense, 470k to GND. The top probe also drives the NPN that
 *          pulls the relay input low, so the pump stops even if this sketch
 *          doesn't. Once the NPN conducts, its base holds the top probe's net near
 *          1 V, so D6 only sees very conductive water: it's a second sign, and D9
 *          is the reliable one. D6 is also U0TXD: the ROM boot log toggles it for
 *          a moment at reset, which only pulses the NPN (pump off) and the top
 *          probe.
 *   D7     common, through a Schottky diode (the other one comes from D8, so the
 *          common is always on while the pump runs)
 *   D8     pump relay input, through 330R; 100k to GND keeps it off during boot
 *   D9     cutoff sense: the relay input itself, through 100k. While D8 is high,
 *          D9 reads low only if the NPN has pulled the relay input down, that is,
 *          if water has reached the top probe
 *   BOOT   short press: read the probes and report now;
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

#include <esp_task_wdt.h>
#include <atomic>

#include <Preferences.h>

uint8_t button = BOOT_PIN;

const uint8_t LEVEL_PINS[] = {D0, D1, D2, D3, D4, D5};  // L1 (lowest) to L6
const uint8_t NUM_LEVELS   = sizeof(LEVEL_PINS) / sizeof(*LEVEL_PINS);
const uint8_t TOP_PIN      = D6;
const uint8_t COMMON_PIN   = D7;
const uint8_t PUMP_PIN     = D8;
const uint8_t CUTOFF_PIN   = D9;  // relay input, through 100k (see the header)

// The common is only powered for a reading, to limit electrolysis on the probes:
// every S_READ_IDLE minutes while the pump is off, and every S_READ_PUMP ms while
// it runs. After the pump stops, one more reading once the water has settled.
const uint32_t SETTLE_READ_MS = 3000;
const uint32_t COMMON_SETTLE_MS = 5;  // common on -> read; 470k pull-downs and the cable

ZigbeeAnalog      zbLevel    = ZigbeeAnalog(10);       // water level (Analog Input)
ZigbeePowerOutlet zbPump     = ZigbeePowerOutlet(11);  // pump
ZigbeePowerOutlet zbLock     = ZigbeePowerOutlet(12);  // lockout
ZigbeeAnalog      zbMaxLevel = ZigbeeAnalog(13);       // settings (Analog Outputs)
ZigbeeAnalog      zbMaxRun   = ZigbeeAnalog(14);
ZigbeeAnalog      zbRise     = ZigbeeAnalog(15);
ZigbeeAnalog      zbReadIdle = ZigbeeAnalog(16);
ZigbeeAnalog      zbReadPump = ZigbeeAnalog(17);
ZigbeePowerOutlet zbReadNow  = ZigbeePowerOutlet(18);  // read now (not in outputs[])
ZigbeeTempSensor  zbTemp     = ZigbeeTempSensor(19);   // chip temperature

// Settings, one Analog Output each, written by Hubitat from the driver's
// preferences. A written value is rounded and clamped to [min, max]; the board
// puts the clamped value back in the attribute, reports it, and keeps it in flash.
// Keep the order and endpoints in sync with SETTINGS in hubitat_driver.groovy.
//
// The refill faults: time a refill from empty to the top level and set these
// above it. The pump stops and the lockout goes on if a refill runs longer than
// S_MAX_RUN, or if the level doesn't go up for S_RISE (hose off or kinked,
// reservoir empty, pump stuck).
//
// The pumping reading interval is capped at 1 s, so a refill can't overshoot
// much between readings (and the control task stays well inside the watchdog).
// 0 means read continuously: a reading takes about 6 ms, all of it in delay(),
// so the other tasks still run. It doesn't add electrolysis, because the common
// is on the whole time the pump runs anyway.
struct Setting {
  const char *name;       // for the log and the cluster's description (<= 32 chars)
  const char *key;        // flash (NVS) key
  ZigbeeAnalog *ep;
  float min, max, def;
  std::atomic<uint32_t> value;  // current value; read by the control task
  std::atomic<bool> dirty;      // written by Hubitat, not yet saved and reported
};

Setting settings[] = {
  {"Maximum level",               "maxlevel", &zbMaxLevel, 1,   6,    5},
  {"Refill time limit (s)",       "maxrun",   &zbMaxRun,   10,  3600, 300},
  {"Rise timeout (s)",            "rise",     &zbRise,     5,   1800, 120},
  {"Idle reading interval (min)", "readidle", &zbReadIdle, 1,   1440, 60},
  {"Pump reading interval (ms)",  "readpump", &zbReadPump, 0,   1000, 250},
};
enum : uint8_t { S_MAX_LEVEL, S_MAX_RUN, S_RISE, S_READ_IDLE, S_READ_PUMP };  // indices into settings[]
const uint8_t NUM_SETTINGS = sizeof(settings) / sizeof(*settings);

// The On/Off outputs. Keep the order and endpoints in sync with CHILD_ENDPOINTS
// and CHILD_NAMES in hubitat_driver.groovy.
struct Output {
  const char *name;
  uint8_t endpoint;
  ZigbeePowerOutlet *ep;
  std::atomic<bool> on;  // current state; written only by the control task, through setOutput()
};

Output outputs[] = {
  {"Pump",    11, &zbPump},
  {"Lockout", 12, &zbLock},  // restored from flash at boot
};
enum : uint8_t { PUMP, LOCKOUT };  // indices into outputs[], same order

// Set by a short press of BOOT, or by Hubitat through endpoint 18: read the probes
// and report now. While the pump runs, the probes are read all the time anyway, so
// it waits until the pump stops.
std::atomic<bool> readNow{false};

// Commands from Hubitat, passed from the Zigbee task to the control task, which is
// the only task that switches the pump and the common.
struct OutputCmd { uint8_t output; bool on; };
QueueHandle_t cmdQ;
TaskHandle_t controlTask = NULL;

// One reading of the probes (see readProbes()). Defined up here, before any
// function, because the Arduino builder puts its generated prototypes (including
// readProbes()'s, which returns a Reading) before the first function.
struct Reading {
  uint8_t level;  // number of wet level probes, 0-6
  bool top;       // top (cutoff) probe wet
};

/************************ Flash *****************************/
static bool loadLockout() {
  Preferences prefs;
  prefs.begin("state", false);  // read-write: creates the namespace on first boot
  bool on = prefs.isKey("lockout") && prefs.getBool("lockout");
  prefs.end();
  return on;
}

static void saveLockout(bool on) {
  Preferences prefs;
  prefs.begin("state", false);
  prefs.putBool("lockout", on);
  prefs.end();
}

// Round and clamp a setting to its range; a value that isn't a number gets the
// default.
static uint32_t clampSetting(uint8_t s, float v) {
  if (isnan(v)) v = settings[s].def;
  if (v < settings[s].min) v = settings[s].min;
  if (v > settings[s].max) v = settings[s].max;
  return (uint32_t)lroundf(v);
}

static void loadSettings() {
  Preferences prefs;
  prefs.begin("settings", false);  // read-write: creates the namespace on first boot
  for (uint8_t s = 0; s < NUM_SETTINGS; s++) {
    float v = prefs.isKey(settings[s].key) ? (float)prefs.getUInt(settings[s].key) : settings[s].def;
    settings[s].value = clampSetting(s, v);
    log_i("%s: %lu", settings[s].name, (unsigned long)settings[s].value);
  }
  prefs.end();
}

static void saveSetting(uint8_t s) {
  Preferences prefs;
  prefs.begin("settings", false);
  prefs.putUInt(settings[s].key, settings[s].value);
  prefs.end();
}

/************************ Outputs *****************************/
// Switch output o and tell Hubitat. Only the control task calls this, both for
// Hubitat's commands and for the board's own changes (refill done, faults).
// As in the hot-tub sketch, it sets the endpoint's On/Off attribute itself and
// sends an On/Off command from that endpoint straight to the hub (coordinator
// 0x0000, endpoint 1), because attribute reports for On/Off never reach the hub
// from this stack. The driver turns the command into the child's switch event.
static void setOutput(uint8_t o, bool on) {
  if (o == PUMP) {
    // Common first, so the probes (and the top probe's cutoff) are live before the
    // pump starts; the pump stops before the common goes off.
    if (on) {
      digitalWrite(COMMON_PIN, HIGH);
      digitalWrite(PUMP_PIN, HIGH);
    } else {
      digitalWrite(PUMP_PIN, LOW);
      digitalWrite(COMMON_PIN, LOW);
    }
  }
  outputs[o].on = on;
  log_i("%s (endpoint %u) %s", outputs[o].name, outputs[o].endpoint, on ? "on" : "off");

  if (!Zigbee.connected()) return;  // not joined yet: the join announcement will tell the hub

  esp_zb_zcl_on_off_cmd_t cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.zcl_basic_cmd.src_endpoint = outputs[o].endpoint;
  cmd.zcl_basic_cmd.dst_endpoint = 1;
  cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
  cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
  cmd.on_off_cmd_id = on ? ESP_ZB_ZCL_CMD_ON_OFF_ON_ID : ESP_ZB_ZCL_CMD_ON_OFF_OFF_ID;

  esp_zb_lock_acquire(portMAX_DELAY);
  esp_zb_zcl_set_attribute_val(outputs[o].endpoint, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                               ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &on, false);
  esp_zb_zcl_on_off_cmd_req(&cmd);
  esp_zb_lock_release();
}

/************************ Probes *****************************/
// Read every probe 3 times, 2 ms apart, and take the majority for each, so a
// ripple or a bubble on one sample doesn't count. The common is powered just for
// the reading, unless the pump is running (then it's already on).
static Reading readProbes() {
  bool commonOn = outputs[PUMP].on;
  if (!commonOn) {
    digitalWrite(COMMON_PIN, HIGH);
    delay(COMMON_SETTLE_MS);
  }
  uint8_t votes[NUM_LEVELS + 1] = {};  // the last one is the top probe
  for (uint8_t k = 0; k < 3; k++) {
    for (uint8_t i = 0; i < NUM_LEVELS; i++) {
      votes[i] += digitalRead(LEVEL_PINS[i]) == HIGH;
    }
    votes[NUM_LEVELS] += digitalRead(TOP_PIN) == HIGH;
    delay(2);
  }
  if (!commonOn) digitalWrite(COMMON_PIN, LOW);

  Reading r = {0, votes[NUM_LEVELS] >= 2};
  for (uint8_t i = 0; i < NUM_LEVELS; i++) {
    if (votes[i] >= 2) r.level++;
  }
  // Log only changes: with continuous readings while pumping, every reading would
  // flood the serial port
  static Reading logged = {0xFF, false};
  if (r.level != logged.level || r.top != logged.top) {
    log_d("probes: level %u, top %s", r.level, r.top ? "wet" : "dry");
    logged = r;
  }
  return r;
}

// Report the level to the hub when it changes, or always when force is set (the
// hourly reading works as a heartbeat). Not joined yet: it's reported later.
static void publishLevel(uint8_t level, bool force) {
  static int sent = -1;  // last level reported
  zbLevel.setAnalogInput(level);
  if (!Zigbee.connected() || (level == sent && !force)) return;
  if (zbLevel.reportAnalogInput()) sent = level;
}

// Read the chip's own temperature sensor and report it. Not joined yet: it's
// reported later. The temperature attribute's reporting must be configured (after
// Zigbee.begin(), as in the hot tub) before the first report, or the Zigbee stack
// aborts; the control task gets here right after Zigbee.begin() returns, so it's
// configured here, on the first call once joined.
static void publishTemperature() {
  if (!Zigbee.connected()) return;
  static bool reportingSet = false;
  if (!reportingSet) {
    reportingSet = zbTemp.setReporting(1, 0, 1);  // also on its own, on a 1 °C change
    if (!reportingSet) return;
  }
  float t = temperatureRead();
  if (isnan(t)) return;
  log_d("chip temperature %.1f C", t);
  zbTemp.setTemperature(t);
  zbTemp.reportTemperature();
}

/************************ Control *****************************/
static uint32_t setting(uint8_t s) { return settings[s].value; }
// Refill state, owned by the control task
uint32_t pumpStart = 0;      // millis() when the refill started
uint32_t lastRise = 0;       // millis() when the level last went up during the refill
uint8_t  bestLevel = 0;      // highest level seen during the refill
bool     settlePending = false;
uint32_t stoppedAt = 0;      // millis() when the pump last stopped

static void stopPump() {
  setOutput(PUMP, false);
  settlePending = true;
  stoppedAt = millis();
}

// A fault: stop the pump and turn the lockout on, until Hubitat turns it off.
static void fault(const char *why) {
  log_w("fault: %s; lockout on", why);
  if (outputs[PUMP].on) stopPump();
  if (!outputs[LOCKOUT].on) {
    saveLockout(true);
    setOutput(LOCKOUT, true);
  }
}

// Runs the pump and the readings in its own task, started before the Zigbee wait
// in setup(), so a refill that's running finishes (or faults) even if the hub goes
// away. It is the only task that switches the pump and the common: Hubitat's
// commands reach it through cmdQ, and every change goes through setOutput().
static void control_task(void *arg) {
  // Subscribe to the task watchdog (5 s, panic on expiry), so if this task hangs
  // the board resets and the pump fails off.
  if (esp_task_wdt_add(NULL) != ESP_OK) {
    log_e("control: could not subscribe to the task watchdog");
  }

  bool wasConnected = false;
  uint32_t lastRead = 0;
  uint8_t level = 0;
  bool haveLevel = false;  // a reading since boot; the first one is taken right away

  for (;;) {
    esp_task_wdt_reset();

    // Each time the board (re)joins, tell Hubitat the real state of everything.
    bool connected = Zigbee.connected();
    if (connected && !wasConnected) {
      for (uint8_t o = 0; o < sizeof(outputs) / sizeof(*outputs); o++) {
        setOutput(o, outputs[o].on);
      }
      if (haveLevel) publishLevel(level, true);
      publishTemperature();
      for (uint8_t s = 0; s < NUM_SETTINGS; s++) settings[s].ep->reportAnalogOutput();
    }
    wasConnected = connected;

    // Commands from Hubitat. Waiting here instead of sleeping means a command is
    // applied as soon as it arrives; the wait is short while the pump runs.
    bool pumping = outputs[PUMP].on;
    OutputCmd c;
    if (xQueueReceive(cmdQ, &c, pdMS_TO_TICKS(pumping ? setting(S_READ_PUMP) : 1000)) == pdTRUE) {
      if (c.output == LOCKOUT) {
        if (c.on && !outputs[LOCKOUT].on) log_w("lockout on (from Hubitat)");
        if (!c.on && outputs[LOCKOUT].on) log_i("lockout cleared");
        if (c.on && outputs[PUMP].on) stopPump();
        if (c.on != outputs[LOCKOUT].on) saveLockout(c.on);
        setOutput(LOCKOUT, c.on);
      } else if (!c.on) {
        if (outputs[PUMP].on) {
          log_i("refill: stopped by Hubitat at level %u", level);
          stopPump();
        } else {
          setOutput(PUMP, false);  // put the attribute back and tell Hubitat
        }
      } else if (outputs[PUMP].on) {
        setOutput(PUMP, true);     // already refilling: just confirm
      } else if (outputs[LOCKOUT].on) {
        log_w("lockout: pump stays off");
        setOutput(PUMP, false);    // put the attribute back and tell Hubitat
      } else {
        Reading r = readProbes();
        lastRead = millis();
        level = r.level;
        haveLevel = true;
        publishLevel(level, false);
        if (r.top) {
          setOutput(PUMP, false);  // put the attribute back and tell Hubitat
          fault("top probe wet before the refill");
        } else if (level >= setting(S_MAX_LEVEL)) {
          // The pump never starts: only the common was powered, for the reading
          log_i("refill: not started, already at level %u (maximum %lu)", level, (unsigned long)setting(S_MAX_LEVEL));
          setOutput(PUMP, false);  // put the attribute back and tell Hubitat
        } else {
          log_i("refill: from level %u to %lu", level, (unsigned long)setting(S_MAX_LEVEL));
          setOutput(PUMP, true);
          pumpStart = lastRise = millis();
          bestLevel = level;
          settlePending = false;
        }
      }
    }

    // New settings from Hubitat: save them, put the clamped value back in the
    // attribute if it was out of range, and report them. A new maximum level or time
    // limit applies to a refill that's already running.
    for (uint8_t s = 0; s < NUM_SETTINGS; s++) {
      if (!settings[s].dirty.exchange(false)) continue;
      uint32_t v = settings[s].value;
      log_i("%s: %lu", settings[s].name, (unsigned long)v);
      saveSetting(s);
      if (settings[s].ep->getAnalogOutput() != (float)v) settings[s].ep->setAnalogOutput(v);
      if (Zigbee.connected()) settings[s].ep->reportAnalogOutput();
    }

    // Readings
    uint32_t now = millis();
    pumping = outputs[PUMP].on;
    bool due;
    if (!haveLevel) {
      due = true;
    } else if (pumping) {
      due = now - lastRead >= setting(S_READ_PUMP);
    } else {
      bool asked = readNow.exchange(false);
      if (asked) {
        // Put endpoint 18's On/Off attribute back to off, so the next On from
        // Hubitat is a change again
        bool off = false;
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_set_attribute_val(18, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                     ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &off, false);
        esp_zb_lock_release();
      }
      due = asked
            || now - lastRead >= setting(S_READ_IDLE) * 60UL * 1000
            || (settlePending && now - stoppedAt >= SETTLE_READ_MS);
    }
    if (!due) continue;

    if (!pumping) settlePending = false;
    Reading r = readProbes();
    lastRead = now;
    level = r.level;
    haveLevel = true;
    publishLevel(level, !pumping);  // every reading with the pump off is reported
    if (!pumping) publishTemperature();

    if (r.top) {
      fault("top probe wet");
    } else if (pumping && digitalRead(CUTOFF_PIN) == LOW) {
      // D8 is high but the relay input is low: the NPN has pulled it down, so water
      // has reached the top probe (D6 can miss it, see the header)
      fault("hardware cutoff tripped (top probe wet)");
    } else if (pumping) {
      if (level > bestLevel) {
        bestLevel = level;
        lastRise = now;
      }
      if (level >= setting(S_MAX_LEVEL)) {
        log_i("refill: reached level %u in %lu s", level, (unsigned long)((now - pumpStart) / 1000));
        stopPump();
      } else if (now - pumpStart >= setting(S_MAX_RUN) * 1000UL) {
        fault("refill ran too long");
      } else if (now - lastRise >= setting(S_RISE) * 1000UL) {
        fault("level not rising");
      }
    }
  }
}

/************************ Zigbee callbacks *****************************/
// Called by the library when Hubitat sends a command for an output, in the Zigbee
// task: the command is queued for the control task.
static void onOutputChange(uint8_t o, bool on) {
  if (xTaskGetCurrentTaskHandle() == controlTask) {
    setOutput(o, on);
  } else {
    OutputCmd c = {o, on};
    if (xQueueSend(cmdQ, &c, 0) != pdTRUE) {
      log_w("%s: command queue full, command dropped", outputs[o].name);
    }
  }
}

// Called by the library when Hubitat writes a setting (Zigbee task), and when the
// sketch sets one with setAnalogOutput(). Rounds and clamps it, and flags it for
// the control task when it changed or was out of range (so the clamped value goes
// back to the attribute).
static void onSettingChange(uint8_t s, float v) {
  uint32_t c = clampSetting(s, v);
  if (c != settings[s].value || (float)c != v) {
    settings[s].value = c;
    settings[s].dirty = true;
  }
}

/********************* Arduino functions **************************/
void setup() {
  // Pump and common off first thing. Before this (reset, bootloader) the pins
  // float, and the 100k on D8 holds the relay input low.
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);
  pinMode(COMMON_PIN, OUTPUT);
  digitalWrite(COMMON_PIN, LOW);

  pinMode(3, OUTPUT);  digitalWrite(3, LOW);   // enable RF switch (active low)
  pinMode(14, OUTPUT); digitalWrite(14, LOW);  // LOW = onboard ceramic antenna

  // Messages go through the core's log macros (log_e, log_w, log_i, log_d), which
  // print only up to the level set at build time (DebugLevel in the FQBN):
  //   error    failures the board can't recover from by itself
  //   warning  faults, the lockout, dropped commands
  //   info     refills, the pump, joins, the settings
  //   debug    every change in the probe readings
  Serial.begin(115200);
  Serial.setDebugOutput(true);

  pinMode(button, INPUT_PULLUP);

  // Probes: external 470k pull-downs, so no internal pulls
  for (uint8_t i = 0; i < NUM_LEVELS; i++) pinMode(LEVEL_PINS[i], INPUT);
  pinMode(TOP_PIN, INPUT);
  pinMode(CUTOFF_PIN, INPUT);  // the relay input is always driven: no pulls


  outputs[LOCKOUT].on = loadLockout();  // before the control task starts
  if (outputs[LOCKOUT].on) log_w("lockout on (kept from before the reboot)");
  loadSettings();

  zbPump.onPowerOutletChange([](bool on) { onOutputChange(PUMP, on); });
  zbLock.onPowerOutletChange([](bool on) { onOutputChange(LOCKOUT, on); });
  zbReadNow.onPowerOutletChange([](bool on) { if (on) readNow = true; });
  zbMaxLevel.onAnalogOutputChange([](float v) { onSettingChange(S_MAX_LEVEL, v); });
  zbMaxRun.onAnalogOutputChange([](float v) { onSettingChange(S_MAX_RUN, v); });
  zbRise.onAnalogOutputChange([](float v) { onSettingChange(S_RISE, v); });
  zbReadIdle.onAnalogOutputChange([](float v) { onSettingChange(S_READ_IDLE, v); });
  zbReadPump.onAnalogOutputChange([](float v) { onSettingChange(S_READ_PUMP, v); });

  zbLevel.setManufacturerAndModel("Espressif", "TreeStandSensor");
  zbLevel.addAnalogInput();
  zbLevel.setAnalogInputDescription("Water level");
  zbLevel.setAnalogInputResolution(1);
  zbLevel.setAnalogInputMinMax(0, NUM_LEVELS);

  for (uint8_t s = 0; s < NUM_SETTINGS; s++) {
    settings[s].ep->setManufacturerAndModel("Espressif", "TreeStandSensor");
    settings[s].ep->addAnalogOutput();
    settings[s].ep->setAnalogOutputDescription(settings[s].name);
    settings[s].ep->setAnalogOutputResolution(1);
    settings[s].ep->setAnalogOutputMinMax(settings[s].min, settings[s].max);
  }

  zbPump.setManufacturerAndModel("Espressif", "TreeStandSensor");
  zbLock.setManufacturerAndModel("Espressif", "TreeStandSensor");
  zbReadNow.setManufacturerAndModel("Espressif", "TreeStandSensor");
  zbTemp.setManufacturerAndModel("Espressif", "TreeStandSensor");
  zbTemp.setMinMaxValue(-40, 125);  // the chip sensor's range, °C
  zbTemp.setTolerance(1);

  Zigbee.addEndpoint(&zbLevel);
  Zigbee.addEndpoint(&zbPump);
  Zigbee.addEndpoint(&zbLock);
  Zigbee.addEndpoint(&zbReadNow);
  Zigbee.addEndpoint(&zbTemp);
  for (uint8_t s = 0; s < NUM_SETTINGS; s++) {
    Zigbee.addEndpoint(settings[s].ep);
  }

  cmdQ = xQueueCreate(8, sizeof(OutputCmd));
  if (!cmdQ) { log_e("command queue alloc failed"); ESP.restart(); }

  log_i("Starting Zigbee...");
  if (!Zigbee.begin(ZIGBEE_ROUTER)) {
    log_e("Zigbee failed to start! Rebooting...");
    ESP.restart();
  } else {
    log_i("Zigbee started successfully!");
  }

  // Put the saved settings in their attributes. This calls onSettingChange(),
  // which sees the same values and does nothing.
  for (uint8_t s = 0; s < NUM_SETTINGS; s++) {
    settings[s].ep->setAnalogOutput(settings[s].value);
  }

  // A new board (never joined, or after a factory reset) waits for the join before
  // starting the control task, so nothing touches the stack while it's being
  // commissioned. A board that has joined before starts it right away, so a refill
  // can't be left running if the hub is down.
  bool firstJoin = esp_zb_bdb_is_factory_new();
  if (!firstJoin) {
    xTaskCreate(control_task, "control", 4096, NULL, 11, &controlTask);
  }

  log_i("Connecting to network");
  while (!Zigbee.connected()) {
    delay(100);
  }
  log_i("Connected to network");

  if (firstJoin) {
    xTaskCreate(control_task, "control", 4096, NULL, 11, &controlTask);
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
    readNow = true;  // short press: read and report now
  }
  delay(100);
}