# Furnace air sensors

A Seeed Studio XIAO ESP32-C6, running as a Zigbee router paired to a Hubitat hub, that
reads the three DHT11 temperature/humidity probes along the furnace's air path. It
replaces the three Tuya Zigbee relay modules that were only there for their probes.

| Probe | Where | Was (Tuya) |
|---|---|---|
| **return** | Before the humidifier | Pre |
| **humidified** | After the humidifier, before the furnace/AC | Test multirelay |
| **supply** | After the furnace/AC | Post |

From those readings, the board itself computes:

- the **dew point** at each probe;
- **ΔT**, the temperature difference from the return and from the humidified air to the supply;
- **Δ dew point**, the dew point difference from the return to the humidified air (what the
  humidifier adds) and from the return to the supply.

The differences are always **downstream minus upstream**. ΔT is positive when heating and
negative when cooling. Δ dew point (humidified − return) is positive when the humidifier
is adding water, and Δ dew point (supply − return) goes negative when the AC is
dehumidifying.

Every value is its own child device in Hubitat. The probe wiring and the read and report
rates are Hubitat preferences that the board keeps in flash, as in the hot tub.

Files:

| File | What |
|---|---|
| `furnace.ino` | The sketch |
| `hubitat_driver.groovy` | The Hubitat parent driver |
| `sketch.yaml` | Board settings for `arduino-cli` (same as `hot-tub/`) |

## Wiring

### Pins

Top view, USB-C up (the same pin positions as every XIAO):

```
                                 ┌───────┐
                             ┌───┤ USB-C ├───┐
                             │   └───────┘   │
       a probe's DATA ──  D0 │●             ●│ 5V  not used
       a probe's DATA ──  D1 │●             ●│ GND ── GND of all three probes
       a probe's DATA ──  D2 │●    XIAO     ●│ 3V3 ── VCC of all three probes
                    free  D3 │●  ESP32-C6   ●│ D10 free
          free (I²C SDA)  D4 │●             ●│ D9  free
          free (I²C SCL)  D5 │●             ●│ D8  free
          free (UART TX)  D6 │●             ●│ D7  free (UART RX)
                             └───────────────┘
```

The three pull-ups go from the 3V3 pin to D0, D1 and D2 (see below).

| XIAO pin | GPIO | Wiring |
|---|---|---|
| D0 | 0 | A probe's DATA, 4.7 kΩ to 3V3 |
| D1 | 1 | A probe's DATA, 4.7 kΩ to 3V3 |
| D2 | 2 | A probe's DATA, 4.7 kΩ to 3V3 |
| 3V3 | | Every probe's VCC, and the top of every pull-up |
| GND | | Every probe's GND |

**The probes can go on D0–D2 in any order.** Which one is on which pin is the **Probe
wiring** preference in Hubitat (see *Finding which probe is which* under Bring-up), so
wire them however is convenient and sort it out in software.

Each probe gets its own pin and its own pull-up. A DHT isn't a bus like the DS18B20s in
the hot tub: you can't put two on one wire.

D0–D2 aren't strapping pins. D4/D5 (I²C) and D7–D10 are still free, for a screen and for
the relays later.

### One probe

Repeat this for each probe, with its own pin and its own resistor:

```
XIAO 3V3 ──────┬──────────────────────────── VCC  ─┐
               │                                   │
             4.7 kΩ                                │
               │                                   │  DHT11 probe
XIAO D0 ───────┴──────────────────────────── DATA  │
                                                   │
XIAO GND ─────────────────────────────────── GND  ─┘
```

All three together, on a perfboard or a terminal strip next to the XIAO:

```
3V3 ───┬───────────────┬───────────────┬────────────────── VCC of all three probes
       │               │               │
     4.7 kΩ          4.7 kΩ          4.7 kΩ
       │               │               │
D0 ────┤        D1 ────┤        D2 ────┤
       │               │               │
   probe DATA      probe DATA      probe DATA

GND ───────────────────────────────────────────────────── GND of all three probes
```

Each resistor goes from the 3V3 rail to its own data line, where the pin and the
probe's DATA wire meet. The three are in parallel off the rail, never one after another
along it.

### The pull-up resistor

- **What it does:** a DHT never drives its data line high. The sensor and the ESP32 only
  pull it low, and the resistor pulls it back up between pulses. Without it, the line
  sits low and nothing works. The firmware reports this as `data line held low`.
- **Where:** from DATA to **3V3**, at the XIAO's end of the cable. At that end, an
  unplugged probe reads as `no response` instead of a floating pin, and the
  resistor stays in the box, away from the furnace's heat.
- **Value:** 4.7 kΩ. The datasheet suggests about 5 kΩ for cables up to 20 m. Anything from
  about 3.3 kΩ to 10 kΩ works on short runs. Use the lower end if a long cable gives
  `timed out` or `bad checksum` errors, because a lower value gives sharper edges.
- **Never pull DATA up to 5 V.** The ESP32-C6's pins aren't 5 V tolerant.
- **Some probes already have one.** Before wiring, with the probe unpowered, measure the
  resistance between its VCC and DATA wires. A few kΩ (typically 4.7k or 10k) means
  there's a pull-up inside the probe. You can then leave the board's out, or keep it as
  long as the two in parallel stay above about 2 kΩ. Megohms or open means the pull-up
  was on the Tuya board, so you need the one on the XIAO.
- The firmware doesn't turn on the ESP32's internal pull-up, on purpose: at about 45 kΩ
  it's too weak for a cable, and it would hide a missing resistor behind flaky reads.

### Before you pull out the Tuya modules

1. **Identify the wires.** Probe colors vary: red is usually VCC and black GND, and DATA
   can be yellow, white, blue or green. Check against the labels on the Tuya board's
   terminals.
2. **Measure the probe voltage.** With a Tuya module still powered, measure VCC–GND at its
   probe terminals. If it's about 3.3 V, those probes have been running at 3.3 V on those
   cables, so wire them to the XIAO's 3V3 exactly as above.
3. **Note the cable lengths.** The DHT11 datasheet is cautious about 3.3 V: one version
   limits the cable to about 1 m at 3.3 V (voltage drop on the supply wire). In practice
   it usually works further than that, but if a probe on a long run fails often, see
   *Long cables* below.

### Long cables

If a probe still fails with a 3.3 kΩ pull-up:

- Run its **GND and DATA as a twisted pair** (two wires of a Cat5/6 pair), and keep the
  cable away from the furnace's 120 V wiring, the inducer motor and the igniter.
- Add a **100 nF ceramic capacitor across VCC and GND at the probe end**. The datasheet
  recommends one, and many probes don't have it.
- As a last resort, **power the probe from 5 V** (the XIAO's 5V pin), with a **BSS138
  level-shifter module** on its data line: the probe's DATA on the HV side (5 V), D0/D1/D2
  on the LV side (3V3). Those modules have 10 kΩ pull-ups on both sides, which replace
  the 4.7 kΩ. Don't connect a probe powered from 5 V straight to the ESP32.

### Probe limits

These probes are the newer DHT11 revision (identified on the bench: it reports tenths of
a degree). That revision claims **−20–60 °C** and **5–95 %RH** (the original DHT11: 0–50 °C,
20–90 %RH), with ±2 °C and ±5 %RH stated only at 25 °C:

- **Supply air while heating** is very dry, near or below the bottom of the DHT11's range, so its
  humidity there has little precision. That's why the humidified probe exists. Heating
  doesn't add or remove water, so while heating, the **humidified dew point** is the
  supply's real dew point, and the supply dew point and Δ dew point (supply − return)
  are mostly noise. They mean something with the fan or AC running. Δ dew point
  (humidified − return) doesn't use the supply probe, so it holds up while heating. The board accepts any low
  humidity (even 0) as a reading, and computes the dew point with at least 1 %RH.
- **Supply air with the AC on** reads near 100 %RH, which is expected.
- **Dew point** inherits the humidity error: about ±1.5 °C (±3 °F) at 50 %RH from one
  DHT11, and a Δ dew point combines the errors of two probes. Small differences (a degree
  or two) are within the noise. To see how far your three probes disagree, put them
  side by side in the same air for an hour and compare.

## How it works

### Reading

Every **read interval** (default 10 s), the board reads the three probes. A read that
fails (bad checksum, timeout, no response) is retried once 2 s later. A DHT needs at
least 1–2 s between reads, so the interval can't go below 2 s. A DHT returns the
measurement it took after the previous read, so a reading is one interval old.

The bits are timed without turning interrupts off, so the Zigbee radio keeps working. The
sensor task runs above the Zigbee task's priority, so no other task cuts in. An
interrupt in the middle of a bit can still garble a reading, but the checksum catches
that and the retry covers it. Persistent failures are wiring.

A probe with no good reading for **3 read intervals (at least 60 s)** is failed, and
the board logs an error. The children keep their last values: Hubitat gets no event for
them, so rules see no change. The board does tell the driver (it reports the Zigbee
cluster's invalid value), and the driver logs an error for each value that isn't current
and lists it in the parent's `faults` attribute. Everything updates again by itself with
the next good reading.

### Dew point

Magnus formula, with Sonntag's (1990) constants over water:

γ = ln(RH/100) + 17.62·T / (243.12 + T), dew point = 243.12·γ / (17.62 − γ), with T in °C.

### Reporting

The same rules as the hot tub, applied to each value on its own:

- A value is reported when it has moved the **report delta** since it was last
  reported (temperatures, dew points and differences use the °F delta, humidities the %RH
  delta), but at most once every **minimum interval**. A change held back by the
  minimum is sent when the minimum is up, unless the value has come back within the
  delta of what was last sent.
- A value not reported for the **maximum interval** is reported anyway (a heartbeat; 0
  turns it off).
- A value that fails or comes back is reported right away, and everything is reported
  when the board (re)joins and on a short press of **BOOT**.

Every report goes straight to the hub (coordinator, endpoint 1), not through bindings,
so nothing needs reconfiguring after a power loss or a Zigbee network rebuild.

## Zigbee endpoints

| Endpoint | Cluster | What |
|---|---|---|
| 10 (0x0A) | Temperature (0x0402) + Humidity (0x0405) | return probe |
| 11 (0x0B) | Temperature + Humidity | humidified probe |
| 12 (0x0C) | Temperature + Humidity | supply probe |
| 13 (0x0D) | Temperature | return dew point |
| 14 (0x0E) | Temperature | humidified dew point |
| 15 (0x0F) | Temperature | supply dew point |
| 16 (0x10) | Temperature | ΔT supply − return |
| 17 (0x11) | Temperature | ΔT supply − humidified |
| 18 (0x12) | Temperature | Δ dew point humidified − return |
| 19 (0x13) | Temperature | Δ dew point supply − return |
| 20–25 (0x14–0x19) | Analog Output (0x000D) | Settings (see Preferences) |

Endpoints 10–12 are the roles (return, humidified, supply), whatever pins their probes
are on. Setting 25, the probe wiring, holds the pin of each role as the digits of one
number: 12 (012) is return on D0, humidified on D1 and supply on D2; 201 is return on D2,
humidified on D0 and supply on D1. The board only accepts the six valid orders, and keeps
its current one for anything else.

The differences travel as temperatures in °C. The driver converts them to °F as
differences (× 1.8, no + 32).

## Building

Same tools settings as `samples/Zigbee_Temperature_Sensor/README.md` (board
XIAO_ESP32C6, Zigbee mode ZCZR, partition scheme Zigbee ZCZR), or use `sketch.yaml` with
`arduino-cli`. No libraries to install: the DHT reading is in the sketch, and Zigbee and
Preferences come with the esp32 core (3.3.x).

Log levels (DebugLevel in the board settings):

| Level | What |
|---|---|
| error | A probe failed (no good reading for 3 read intervals); failures the board can't recover from by itself |
| warning | Failed reads (after the retry) |
| info | Joins, settings, a failed probe reading again |
| debug | Every reading, retry and report |
| verbose | The raw DHT frames (5 bytes) |

**BOOT:** a short press reports everything now; hold 3 s to factory-reset Zigbee and
leave the network.

## Hubitat

1. Add `hubitat_driver.groovy` under **Drivers Code**.
2. Pair the board as in `samples/Zigbee_Temperature_Sensor/README.md`.
3. On the new device's page, set the driver to **ESP32-C6 Furnace air sensors with DHT11**.
4. Click **Configure**. This creates the children, sends the preferences, and reads
   everything.
5. Set the preferences and click **Save Preferences**.

Children:

| Child | Driver | Attributes |
|---|---|---|
| return, humidified, supply | Generic Component Omni Sensor | `temperature`, `humidity` |
| return/humidified/supply dew point | Generic Component Temperature Sensor | `temperature` |
| ΔT (supply − return), ΔT (supply − humidified) | Generic Component Temperature Sensor | `temperature` (a difference) |
| Δ dew point (humidified − return), Δ dew point (supply − return) | Generic Component Temperature Sensor | `temperature` (a difference) |

The names are in `CHILDREN` in the driver. They're only applied when a child is created,
so after changing them, click **Reset Child Names**.

The parent has `faults`: `none`, or the values the board currently can't read (for
example `supply temperature, supply humidity, supply dew point, ...` when the supply probe
is unplugged). It's a good trigger for a notification rule.

**Refresh** reads every value and setting from the board.

### Preferences

| Preference | Default | Range |
|---|---|---|
| Read the probes every | 10 s | 2–600 s |
| Report a temperature that changed by | 0.5 °F | 0.1–10 °F |
| Report a humidity that changed by | 1 %RH | 0.1–20 %RH |
| Report each value at most every | 30 s | 0–600 s (0 = every reading) |
| Report each value at least every | 300 s | 0–3600 s (0 = never) |
| Probe wiring | return D0, humidified D1, supply D2 | Any of the six orders |

The parent shows the wiring the board is using in `probeWiring`. A new wiring applies at
the board's next reading. The board keeps the readings per pin, so changing it doesn't
make anything fail or wait: the children just jump to their new probe's values.

If a value the board reports back doesn't match the preference, the driver logs a
warning.

The temperature delta also applies to the dew points and differences. A DHT11 reads
whole degrees Celsius (1.8 °F steps) and whole %RH, except newer ones that add tenths, so
deltas below that only matter for the dew points and differences.

## Bring-up

1. Wire one probe, flash with DebugLevel **debug**, and watch the serial log: every 10 s
   you should see `D0 (return): 21.0°C 35.0%` (the pin, then the role it has now).
2. If not, the message says what's wrong:

   | Message | Usually |
   |---|---|
   | `data line held low` | No pull-up, DATA shorted to GND, or DATA and GND swapped |
   | `no response` | Probe unplugged, no power on VCC, DATA on the wrong pin, or a DHT11 set as a DHT22 (its start pulse is too short for a DHT11) |
   | `timed out in the middle of the frame` | Weak edges: long cable, pull-up too large |
   | `bad checksum` | Noise on the cable, weak edges |
   | `reading out of range` | Usually a DHT22 set as a DHT11 |

3. Add the other two probes, pair, and set up Hubitat.
4. Find which probe is which (below), and set **Probe wiring**.

### Finding which probe is which

Breathe on one probe (or hold it in your hand) and see which pin's humidity jumps:

- **In the serial log** (DebugLevel debug), the jump shows on a pin: `D2 (supply): ...
  78.0%` while you breathe on the return probe means the return probe is on D2.
- **In Hubitat**, the jump shows on a child, and `probeWiring` on the parent says which
  pin that child is on now. With the default wiring, if the **supply** child jumps while
  you breathe on the return probe, the return probe is on D2.

Do it for two of the probes (the third is on the pin left over), pick the matching
**Probe wiring**, and **Save Preferences**. Then breathe on each again to check that its
own child jumps.
