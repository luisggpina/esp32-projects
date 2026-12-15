# Christmas tree stand water level sensor and refill pump

A Seeed Studio XIAO ESP32-C6, running as a Zigbee router paired to a Hubitat hub, that
measures the water level in a Christmas tree stand and refills it with a USB pump.

- Six probes at different heights give the level: the number of probes under water,
  0–6.
- A seventh probe above them is a hardware cutoff: water on it stops the pump through
  a transistor, whatever the firmware is doing.
- Hubitat starts a refill by turning the pump on. The board stops the pump at the
  maximum level, or on a fault, and then turns the lockout on.
- Every setting is a Hubitat preference, and the board keeps it in flash.

Files:

| File | What |
|---|---|
| `tree-stand.ino` | The sketch |
| `hubitat_driver.groovy` | The Hubitat parent driver |
| `sketch.yaml` | Board settings for `arduino-cli` (same as `hot-tub/`) |
| `wiring.svg`, `interlock.svg`, `pump-output.svg` | The schematics |

## How it works

### Probes

The probes are solid 22 AWG wires clamped **by their insulation** in an aluminum ground
bus bar (a breaker panel ground bar kit), with about ¼" of bare wire sticking out and
bent down so drips fall off. The bar itself is the common. A probe reads wet when water
connects its tip to the bar. The common wire is the only one clamped bare, at the top of
the bar where it stays dry.

The common is only powered while the probes are read, to limit electrolysis:

- With the pump off: every **idle reading interval** (default 60 min), on a short press
  of **BOOT**, on **Refresh** in Hubitat, and once more 3 s after a refill ends, when
  the water has settled.
- With the pump on: every **pumping reading interval** (default 250 ms, 0 =
  continuously). The pump output keeps the common powered for the whole refill anyway
  (see the diode OR below).

Each reading samples every probe 3 times, 2 ms apart, and takes the majority. The level
is the number of wet level probes. There's no mapping from pins to heights, so the level
probes can go to D0–D5 in any order.

### Refills

Turning the pump on in Hubitat means "refill":

1. The board reads the probes (only the common is powered).
2. If the lockout is on, the top probe is wet, or the level is already at the maximum,
   the pump **never starts**, and the board answers with Off.
3. Otherwise the pump runs until the level reaches the maximum, and the board turns it
   off itself.

Turning the pump off in Hubitat stops a refill.

### Faults and the lockout

Each of these stops the pump and turns the **lockout** on:

| Fault | Why |
|---|---|
| Top probe wet (at any reading) | Overfilled; the hardware cutoff has already stopped the pump |
| Refill longer than the **refill time limit** | Something is wrong; don't run forever |
| Level not rising for the **rise timeout** | Hose off or kinked (water on the floor), reservoir empty, pump stuck |

While the lockout is on, the pump can't run. Turn the lockout off in Hubitat to clear
it. You can also turn it on by hand. It's kept in flash, so a reboot doesn't clear it.

### Hardware cutoff

The top probe also drives an NPN that pulls the relay input to ground. When water
reaches it, the pump stops even if the firmware has hung or has a bug. It's a switch,
not a latch: when the water drops below the top probe, the relay input follows D8 again.
If the firmware has failed with the pump on, the pump then cycles at the top probe
instead of overflowing.

The firmware sees the cutoff on **D9**, which reads the relay input itself through
100 kΩ: during a refill D8 is high, so D9 reading low means the NPN has pulled the relay
input down, and the firmware stops the pump and latches the lockout. The top probe also
goes to D6, but that's only a second sign: once the NPN conducts, its base holds the
top probe's net near 1 V, below what the ESP32 reads as high, so D6 only sees very
conductive water. D9 doesn't depend on the water at all.

Both diodes of the common feed from D7 and D8, so the probes (and the cutoff) are
powered whenever the pump output is high, even if a bug leaves D7 off.

The cutoff doesn't help if the water never reaches the top probe (a hose off). The rise
timeout covers that.

## Parts

| Part | Notes |
|---|---|
| Seeed Studio XIAO ESP32-C6 | On its dev board, which mounts on the standoffs; wired to the interlock perfboard |
| 1-channel 5 V relay module, active-high | Check it has a flyback diode across the coil (almost all do) |
| NPN transistor | Any small-signal NPN (2N3904, 2N2222, or the NTE199-type "high gain" one) |
| 2× Schottky diode | BAT85, 1N5817 or 1N5819 (low drop matters, see below) |
| 1N5819 or 1N4001–1N4007 | Across the pump output (doesn't need to be Schottky; not a 1N4148, too small) |
| Resistors | 330 Ω, 10 kΩ, 4× 100 kΩ (two of them in parallel, or one 47 kΩ instead), 7× 470 kΩ (an 8-pin bussed SIP network has exactly 7) |
| 470–1000 µF electrolytic | On the 5 V rail, near the XIAO |
| 0.1 µF ceramic, X7R, 50 V ("104") | Across the pump output |
| Ground bar kit, aluminum | Square D 18- or 23-terminal (about ⅜" between terminals) |
| Solid 22 AWG wire, heat-shrink | Probes; heat-shrink where the set screws clamp the insulation |
| Cat5/6 cable with RJ45 plugs | 8 conductors: 6 levels, top, common |
| 3-gang plastic box, 3-keystone plate | Plastic, not metal: metal blocks Zigbee |
| Keystones: RJ45, USB-C, USB-A | USB-C and USB-A are female to male; the USB-C one plugs straight into the dev board |
| RJ45 lever-terminal breakout | On the back of the RJ45 keystone; the 8 probe wires go from its levers to the interlock board |
| USB-A breakout (female, with terminals) | The USB-A keystone plugs into it; the relay, the diode and the capacitor are wired to its terminals |
| USB pump | Submersible, 5 V |
| USB charger, 2 A or more | Board, relay coil (~70 mA) and pump share it, all through the XIAO's USB-C |
| Perfboard, M2/M3 standoffs | For the dev board, the relay module and the interlock perfboard; flat-head screws countersunk from the outside of the box |

## Pins

| XIAO pin | GPIO | Function | Wiring |
|---|---|---|---|
| D0–D5 | 0, 1, 2, 21, 22, 23 | Level probes L1–L6 (input) | 470 kΩ to GND each |
| D6 | 16 | Top probe sense (input) | 470 kΩ to GND |
| D7 | 17 | Common (output) | Through a Schottky to the common |
| D8 | 19 | Pump (output) | Through 330 Ω to relay IN; 100 kΩ to GND; through a Schottky to the common |
| D9 | 20 | Cutoff sense (input) | Through 100 kΩ to relay IN |
| 5V, GND | | Power | Power comes in on the XIAO's USB-C; its 5V pin feeds the 5 V rail |

The inputs use the **external** 470 kΩ pull-downs; the sketch doesn't turn on the internal
ones. The ESP32-C6 needs about 0.75 × 3.3 V ≈ 2.5 V to read a high. With the internal
~45 kΩ pull-downs, the diode drop and the water's resistance would leave too little
margin, which is also why the OR diodes are Schottky.

D6 is also the chip's UART TX: the ROM boot log toggles it for a moment at reset. That
only pulses the NPN (pump off) and the top probe, so it's harmless.

The 100 kΩ on D8 keeps the pump off while the board boots and the pin floats.

### RJ45

| RJ45 pin | Probe |
|---|---|
| 1–6 | L1–L6 (any order) |
| 7 | Top |
| 8 | Common |

## Schematics

### Overview

![Wiring overview](wiring.svg)

The USB-C keystone plugs straight into the XIAO's USB-C port, so the board is powered,
and can be flashed, through the plate. The XIAO's 5V pin feeds the 5 V rail: the relay's
VCC and the relay's COM, so the pump's current also comes in through the XIAO's USB-C.
The bulk capacitor on the rail keeps the pump's start from browning out the ESP32.

### Interlock board

![Interlock board schematic](interlock.svg)

- **Common:** D7 and D8 each feed the common through a Schottky diode, cathodes (the
  bands) toward the common. The common goes out on RJ45 pin 8 to the bus bar, clamped
  bare at the top.
- **Pump drive:** D8 drives relay IN through 330 Ω. The 100 kΩ keeps it low while the
  board boots.
- **Hardware cutoff:** the top probe goes to D6 (with its own 470 kΩ to ground) and,
  through 10 kΩ, to the NPN's base (with 50 kΩ from base to ground: two 100 kΩ in parallel, or one 47 kΩ). The NPN's collector
  is on the relay IN side of the 330 Ω, and its emitter is on ground. When water
  reaches the top probe, the common feeds the base through the water and the 10 kΩ,
  the NPN turns on and pulls relay IN low, and the pump stops. With 10 kΩ on the base,
  the water path can be up to about 15 kΩ and still switch it. Check your NPN's pin
  order on its datasheet: TO-92 pinouts vary.
- **Cutoff sense:** D9 reads relay IN through 100 kΩ, so the firmware knows when the
  NPN has stopped the pump.
- **Level probes:** each of L1–L6 goes straight to D0–D5, with its own 470 kΩ to
  ground.

### Pump output

![Pump output schematic](pump-output.svg)

Both parts go on the terminals of the USB-A breakout that the USB-A keystone plugs into.

- **1N5819 (or 1N4001–1N4007):** when the relay opens, the pump motor's inductance
  drives the line negative; the diode lets that current circulate instead of arcing
  across the relay contacts and putting noise on the shared 5 V and ground.
- **0.1 µF:** filters brush noise coming back along the pump cable. Keep its legs
  short. It can't stop the cable itself from radiating; if Zigbee drops messages
  during refills, add a clip-on ferrite on the pump cable outside the box and keep it
  away from the antenna.
- Only VBUS is switched; ground goes straight through. The pump doesn't use the data
  lines.

## Enclosure

A plastic 3-gang box with a 3-keystone plate: RJ45 (probes), USB-C (power), USB-A
(pump).

- Mount the boards on M2/M3 standoffs, either through the bottom of the box
  (countersunk flat-head screws, so the box still sits flush) or on a plastic backplate
  screwed to it.
- Keystones stick about an inch into the box, plus the cables plugged into their backs:
  keep that space clear, and pick standoff heights that keep the boards below them.
- Keep the C6's antenna away from the relay and the wiring, toward the open side of the
  box.
- Mount the box above the stand, not on the floor, so a spill during a refill doesn't
  reach it.

## Zigbee endpoints

| Endpoint | Cluster | What |
|---|---|---|
| 10 (0x0A) | Analog Input (0x000C) | Water level, 0–6 |
| 11 (0x0B) | On/Off (0x0006) | Pump (on = refill) |
| 12 (0x0C) | On/Off (0x0006) | Lockout |
| 13 (0x0D) | Analog Output (0x000D) | Maximum level |
| 14 (0x0E) | Analog Output (0x000D) | Refill time limit (s) |
| 15 (0x0F) | Analog Output (0x000D) | Rise timeout (s) |
| 16 (0x10) | Analog Output (0x000D) | Idle reading interval (min) |
| 17 (0x11) | Analog Output (0x000D) | Pumping reading interval (ms) |
| 18 (0x12) | On/Off (0x0006) | Read now (the driver's Refresh) |
| 19 (0x13) | Temperature Measurement (0x0402) | The ESP32-C6's chip temperature |

As in the hot tub, the board doesn't send attribute reports for On/Off: whenever an
output changes, it sends an On/Off command from that output's endpoint to the hub
(coordinator 0x0000, endpoint 1), and the driver turns it into the child's switch event.

The level and the settings are reported through bindings (set up by **Configure**). The
settings are written by the hub; the board rounds and clamps each one to its range,
keeps it in flash, and reports it back.

## Building

Same tools settings as `samples/Zigbee_Temperature_Sensor/README.md` (board
XIAO_ESP32C6, Zigbee mode ZCZR, partition scheme Zigbee ZCZR), or use `sketch.yaml` with
`arduino-cli`. The sketch uses the esp32 core 3.3.x Zigbee API (the `esp_zb_*` calls and
`ZigbeeAnalog`, like the hot tub).

Log levels (DebugLevel in the board settings):

| Level | What |
|---|---|
| error | Failures the board can't recover from by itself |
| warning | Faults, the lockout, dropped commands |
| info | Refills, the pump, joins, the settings |
| debug | Every change in the probe readings |

**BOOT:** a short press reads the probes and reports now; hold 3 s to factory-reset
Zigbee and leave the network.

## Hubitat

1. Add `hubitat_driver.groovy` under **Drivers Code**.
2. Pair the board as in `samples/Zigbee_Temperature_Sensor/README.md`.
3. On the new device's page, set the driver to **ESP32-C6 Tree stand water level**.
4. Click **Configure**. This creates the children, binds the endpoints, and sends the
   preferences.
5. Set the preferences and click **Save Preferences**. After a firmware change that
   adds endpoints, click **Configure** again.

The device has:

- `waterLevel` (0–6) and `maxLevel` attributes.
- `temperature`: the ESP32-C6's own chip temperature, reported with every reading while
  the pump is off. It runs a few degrees above the air in the box. It's mostly there so
  the device has a standard attribute, which apps like Watchtower need to pick it.
- Two children, using Hubitat's **Generic Component Switch** driver:
  - **pump:** on starts a refill; the board turns it off when the refill ends.
  - **lockout:** on after a fault; turn it off to clear it.

**Refresh** makes the board read the probes and report the level (through endpoint
18), then reads everything back. Otherwise the level can be up to one idle reading
interval old. During a refill the probes are read all the time anyway, so the board
takes the extra reading after the pump stops.

### Preferences

| Preference | Default | Range |
|---|---|---|
| Maximum level | 5 | 1–6 |
| Refill time limit | 300 s | 10–3600 s |
| Rise timeout | 120 s | 5–1800 s |
| Idle reading interval | 60 min | 1–1440 min |
| Pumping reading interval | 250 ms | 0–1000 ms (0 = continuously) |

If a value the board reports back doesn't match the preference, the driver logs a
warning.

A new maximum level or time limit applies to a refill that's already running.

Reading continuously while pumping stops a refill closest to the target, but ripples
near a probe can end it a little early (the pump stops on the first reading at the
maximum). The settle reading 3 s later reports the true level.

### Automatic refills

The board doesn't refill on its own. Use a rule, for example: when `waterLevel` is 2 or
less, turn the pump child on. It acts within one idle reading interval.

## Testing

Before trusting it with the tree:

1. **Cutoff in a cup:** with the pump output on, dip the top probe and the bar in a cup
   of the stand's water. The relay must drop out, and the log must show
   `hardware cutoff tripped` (D9 read low) with the lockout on. Take it out: the relay
   stays off, because the firmware has latched the lockout.
2. **Damp probe:** wet the top probe and take it out of the water, so it's damp but
   not submerged. Relay IN must still read high (the NPN stays off). If it doesn't,
   lower the base pull-down (the 2× 100 kΩ).
3. **Levels:** dip the bar progressively deeper and check that `waterLevel` counts up.
4. **Timing:** time a refill from empty to the top level, and set the refill time limit
   and the rise timeout above it.
5. **Hose off:** start a refill with the hose out of the stand (into a bucket): the rise
   timeout must stop it and turn the lockout on.
6. **Relay switching:** the series resistor on relay IN is 330 Ω. Check the relay still
   switches reliably; if the module's input draws a lot, measure its current and use a
   smaller resistor.

## Notes

- **Corrosion:** the bare copper tips and the aluminum bar corrode slowly in sap water.
  With the common powered only for readings, they should last a season. Tinning the tips
  helps.
- **Insulation under the set screws:** tighten them only until the wire is snug. A
  screw that cuts through the insulation shorts that probe to the common, and it reads
  wet forever.
- **Placement:** put the top probe a little below the rim: the pump keeps pushing water
  for a moment after it's cut, plus whatever drains back from the hose.
