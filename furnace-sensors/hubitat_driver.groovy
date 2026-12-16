/*
 * ESP32-C6 furnace air sensors (parent driver)
 *
 * For the furnace sketch, which exposes:
 *   - Temperature Measurement (0x0402) + Relative Humidity (0x0405), one endpoint
 *     per DHT11 probe: 0x0A return, 0x0B humidified, 0x0C supply
 *   - Temperature Measurement, computed on the board:
 *       0x0D-0x0F dew point at each probe
 *       0x10 supply - return temperature, 0x11 supply - humidified temperature
 *       0x12 humidified - return dew point, 0x13 supply - return dew point
 *   - Analog Output (0x000D), one per setting: 0x14-0x19 (see SETTINGS)
 *
 * Creates one child per endpoint 0x0A-0x13: the probes use Hubitat's built-in
 * "Generic Component Omni Sensor" (temperature and humidity in one device), the
 * rest "Generic Component Temperature Sensor". CHILDREN must list the endpoints in
 * the same order as in furnace.ino. Child labels are only set when a child is
 * created; use Reset Child Names to apply the names to existing children.
 *
 * The differences are differences: in °F they're the °C difference x 1.8, without
 * the +32. They're downstream minus upstream: ΔT is positive when heating and
 * negative when cooling, and Δ dew point (humidified - return) is what the
 * humidifier adds.
 *
 * The board sends every report itself, straight to the hub (no bindings): each
 * value on its own, when it changes, at least every 5 min (by default), and all of
 * them when the board (re)joins. Only changed values become events.
 *
 * A value the board can't compute (a probe with no good reading) arrives as the
 * cluster's invalid value. The child keeps its last value (no event, so rules see
 * no change), an error is logged, and the parent's "faults" attribute lists the
 * values that aren't current ("none" when everything is fine).
 *
 * The probes can be wired to D0-D2 in any order: the "Probe wiring" preference
 * tells the board which pin each one is on (see PROBE_ORDERS).
 *
 * Settings: each preference in SETTINGS is an Analog Output on the board, in the
 * same order as settings[] in furnace.ino. Save Preferences writes the ones that
 * differ from what the board has; Configure writes them all. The board rounds and
 * clamps each value, keeps it in flash (so it survives a power loss without the
 * hub), and reports what it applied, which shows up as the parent's attribute of
 * the same name. If that differs from the preference, a warning is logged.
 */

import hubitat.zigbee.zcl.DataType

metadata {
    definition(name: "ESP32-C6 Furnace air sensors with DHT11", namespace: "luisggpina", author: "Luis Pina") {
        capability "Configuration"
        capability "Refresh"
        capability "Sensor"
        command "resetChildNames"
        attribute "faults", "string"
        // The settings the board is using, as it reports them (see SETTINGS)
        attribute "readInterval", "number"
        attribute "reportTempDelta", "number"
        attribute "reportHumidityDelta", "number"
        attribute "reportMinInterval", "number"
        attribute "reportMaxInterval", "number"
        attribute "probeOrder", "number"
        attribute "probeWiring", "string"  // probeOrder in words
    }
    preferences {
        SETTINGS.each { Map s ->
            if (s.isProbeOrder) {
                input name: s.name, type: "enum", title: s.title, description: s.description,
                      options: PROBE_ORDERS.collect { k, v -> [(k): v] }, defaultValue: "${s.def}"
            } else {
                input name: s.name, type: "decimal", title: s.title, description: s.description,
                      range: "${s.min}..${s.max}", defaultValue: s.def
            }
        }
        input name: "logEnable", type: "bool", title: "Enable debug logging (turns itself off after 30 min)", defaultValue: false
    }
}

// The board's probe orders: the pin numbers of the return, humidified and supply
// probes as the digits of one number (12 = 012: return D0, humidified D1, supply
// D2). The board accepts only these six. The options of the "Probe wiring"
// preference (the SETTINGS entry with isProbeOrder). Hubitat doesn't let one
// @Field's initializer use another, so SETTINGS can't hold this map itself.
@groovy.transform.Field static final Map<String, String> PROBE_ORDERS = [
    "12":  "return D0, humidified D1, supply D2",
    "21":  "return D0, humidified D2, supply D1",
    "102": "return D1, humidified D0, supply D2",
    "120": "return D1, humidified D2, supply D0",
    "201": "return D2, humidified D0, supply D1",
    "210": "return D2, humidified D1, supply D0",
]

// One Analog Output endpoint per setting, in the same order as settings[] in
// furnace.ino. The preference and the parent's attribute share the name. The
// ranges match the board's, which clamps whatever it gets.
@groovy.transform.Field static final List<Map> SETTINGS = [
    [ep: 0x14, name: "readInterval", unit: "s", min: 2, max: 600, def: 10,
     title: "Read the probes every (s)", description: "2-600 s"],
    [ep: 0x15, name: "reportTempDelta", unit: "°F", min: 0.1, max: 10, def: 0.5,
     title: "Report a temperature that changed by (°F)", description: "Also dew points and differences; 0.1-10 °F"],
    [ep: 0x16, name: "reportHumidityDelta", unit: "%", min: 0.1, max: 20, def: 1,
     title: "Report a humidity that changed by (%RH)", description: "0.1-20 %RH"],
    [ep: 0x17, name: "reportMinInterval", unit: "s", min: 0, max: 600, def: 30,
     title: "Report each value at most every (s)", description: "0 reports every reading; 0-600 s"],
    [ep: 0x18, name: "reportMaxInterval", unit: "s", min: 0, max: 3600, def: 300,
     title: "Report each value at least every (s)", description: "Even if it didn't change; 0 turns this off; 0-3600 s"],
    [ep: 0x19, name: "probeOrder", unit: "", def: 12, isProbeOrder: true,
     title: "Probe wiring", description: "Which pin each probe's DATA is on"],
]


// One child per endpoint, in the same order as in furnace.ino. kind: "probe"
// (temperature + humidity), "temp" (a temperature), "delta" (a difference).
@groovy.transform.Field static final List<Map> CHILDREN = [
    [ep: 0x0A, name: "return",                             kind: "probe"],
    [ep: 0x0B, name: "humidified",                         kind: "probe"],
    [ep: 0x0C, name: "supply",                             kind: "probe"],
    [ep: 0x0D, name: "return dew point",                   kind: "temp"],
    [ep: 0x0E, name: "humidified dew point",               kind: "temp"],
    [ep: 0x0F, name: "supply dew point",                   kind: "temp"],
    [ep: 0x10, name: "ΔT (supply - return)",               kind: "delta"],
    [ep: 0x11, name: "ΔT (supply - humidified)",           kind: "delta"],
    [ep: 0x12, name: "Δ dew point (humidified - return)",  kind: "delta"],
    [ep: 0x13, name: "Δ dew point (supply - return)",      kind: "delta"],
]

@groovy.transform.Field static final Map<String, String> CHILD_DRIVERS = [
    probe: "Generic Component Omni Sensor",
    temp:  "Generic Component Temperature Sensor",
    delta: "Generic Component Temperature Sensor",
]

void installed() {
    createChildren()
}

void updated() {
    createChildren()
    unschedule("logsOff")
    if (logEnable) runIn(1800, "logsOff")
    List<String> cmds = writeSettings(false)
    if (cmds) sendZigbee(cmds)
}

// A setting's preference, or its default if it was never saved
BigDecimal settingValue(Map s) {
    def v = settings[s.name]
    return ((v != null) ? v : s.def) as BigDecimal
}

// Write the settings to the board: all of them, or only those that differ from
// what the board last reported. The board reports each value it applies back.
List<String> writeSettings(boolean all) {
    List<String> cmds = []
    SETTINGS.each { Map s ->
        BigDecimal want = settingValue(s)
        def have = device.currentValue(s.name)
        if (all || have == null || (have as BigDecimal).compareTo(want) != 0) {
            if (logEnable) log.debug "writing ${s.name} = ${want}"
            Integer bits = Float.floatToIntBits(want as float)
            cmds += zigbee.writeAttribute(0x000D, 0x0055, DataType.FLOAT4, bits, [destEndpoint: s.ep])
        }
    }
    return cmds
}

void logsOff() {
    log.info "${device.displayName}: debug logging turned off"
    device.updateSetting("logEnable", [value: "false", type: "bool"])
}

String childDni(Integer ep) {
    return "${device.id}-${ep}"
}

void createChildren() {
    CHILDREN.each { Map c ->
        String dni = childDni(c.ep)
        if (!getChildDevice(dni)) {
            String label = "${device.displayName} ${c.name}"
            addChildDevice("hubitat", CHILD_DRIVERS[c.kind], dni,
                           [name: label, label: label, isComponent: false])
        }
    }
}

void resetChildNames() {
    CHILDREN.each { Map c ->
        getChildDevice(childDni(c.ep))?.setLabel("${device.displayName} ${c.name}")
    }
}

// The board sends everything straight to the hub, so nothing needs binding, and
// nothing needs to be configured again after a power loss or a Zigbee network
// rebuild. Don't configure reporting: the board sets up its own reporting entries
// at every boot (see noAutoReporting() in furnace.ino), and its reports fail
// without them. Configure creates the children, writes all the settings, and
// reads everything. Running it again is harmless.
List<String> configure() {
    createChildren()
    if (device.currentValue("faults") == null) sendEvent(name: "faults", value: "none")
    List<String> cmds = writeSettings(true)
    cmds += refresh()
    return cmds
}

List<String> refresh() {
    List<String> cmds = []
    CHILDREN.each { Map c -> cmds += readChild(c) }
    SETTINGS.each { Map s ->
        cmds += zigbee.readAttribute(0x000D, 0x0055, [destEndpoint: s.ep])
    }
    return cmds
}

List<String> readChild(Map c) {
    List<String> cmds = zigbee.readAttribute(0x0402, 0x0000, [destEndpoint: c.ep])
    if (c.kind == "probe") cmds += zigbee.readAttribute(0x0405, 0x0000, [destEndpoint: c.ep])
    return cmds
}

void sendZigbee(List<String> cmds) {
    sendHubCommand(new hubitat.device.HubMultiAction(cmds, hubitat.device.Protocol.ZIGBEE))
}

// Called by a child's Refresh button
void componentRefresh(cd) {
    Integer ep = cd.deviceNetworkId.tokenize('-').last() as Integer
    Map c = CHILDREN.find { it.ep == ep }
    if (c) sendZigbee(readChild(c))
}

void parse(String description) {
    Map d = zigbee.parseDescriptionAsMap(description)
    if (logEnable) log.debug "parse: ${d}"

    // Attribute reports and read responses. (Write responses have no value.)
    String epHex = d?.endpoint ?: d?.sourceEndpoint
    if (!epHex || !d?.value) {
        return
    }
    Integer ep = Integer.parseInt(epHex, 16)
    if (d.clusterInt == 0x0402 && d.attrInt == 0x0000) {
        handleTemperature(ep, d.value)
    } else if (d.clusterInt == 0x0405 && d.attrInt == 0x0000) {
        handleHumidity(ep, d.value)
    } else if (d.clusterInt == 0x000D && d.attrInt == 0x0055) {
        handleSetting(ep, d.value)
    }
}

// A setting's value as the board applied it (a float, big-endian hex here)
void handleSetting(Integer ep, String valueHex) {
    Map s = SETTINGS.find { it.ep == ep }
    if (!s) {
        log.warn "No setting for endpoint ${ep}"
        return
    }
    Float f = Float.intBitsToFloat(Long.parseLong(valueHex, 16) as Integer)
    // One decimal (the board's finest step), and none for whole numbers
    BigDecimal v = (f as BigDecimal).setScale(1, BigDecimal.ROUND_HALF_UP)
    if (v.remainder(BigDecimal.ONE).signum() == 0) v = v.setScale(0)
    sendEvent(name: s.name, value: v, unit: s.unit,
              descriptionText: "${device.displayName} ${s.name} is ${v} ${s.unit}")
    if (s.name == "probeOrder") {
        String wiring = PROBE_ORDERS[v.toString()] ?: "unknown (${v})"
        sendEvent(name: "probeWiring", value: wiring, descriptionText: "${device.displayName} probes: ${wiring}")
    }
    BigDecimal want = settingValue(s)
    if (v.compareTo(want) != 0) {
        log.warn "${device.displayName}: the board has ${s.name} = ${v} ${s.unit}, the preference is ${want} " +
                 "(it was clamped to the allowed range, or hasn't been sent yet: Save Preferences sends it)"
    }
}

// Keep the "faults" attribute: the children (and, for a probe, which of its
// values) that the board reports as invalid.
void setFault(String what, boolean faulty) {
    List<String> faults = (state.faults ?: []) as List<String>
    boolean had = what in faults
    if (faulty == had) return
    if (faulty) {
        faults << what
        log.error "${device.displayName}: ${what}: the board has no reading, keeping the last value"
    } else {
        faults.remove(what)
        log.info "${device.displayName}: ${what}: reading again"
    }
    state.faults = faults
    sendEvent(name: "faults", value: faults ? faults.join(", ") : "none")
}

void handleTemperature(Integer ep, String valueHex) {
    Map c = CHILDREN.find { it.ep == ep }
    def child = c ? getChildDevice(childDni(ep)) : null
    if (!child) {
        log.warn "No child device for endpoint ${ep}"
        return
    }
    String what = (c.kind == "probe") ? "${c.name} temperature" : c.name
    Integer raw = hexStrToSignedInt(valueHex)
    if (raw == -32768) {  // 0x8000 = invalid: the board has no value
        setFault(what, true)
        return
    }
    setFault(what, false)
    BigDecimal celsius = raw / 100.0
    String scale = location.temperatureScale
    BigDecimal t
    if (scale == "F") {
        t = (c.kind == "delta") ? celsius * 9 / 5 : celsius * 9 / 5 + 32
    } else {
        t = celsius
    }
    t = t.setScale(1, BigDecimal.ROUND_HALF_UP)
    // Pass on only changes (a heartbeat report usually repeats the last value)
    def current = child.currentValue("temperature")
    if (current != null && (current as BigDecimal) == t) {
        return
    }
    child.parse([[name: "temperature", value: t, unit: "°${scale}",
                  descriptionText: "${child.displayName} temperature is ${t}°${scale}"]])
}

void handleHumidity(Integer ep, String valueHex) {
    Map c = CHILDREN.find { it.ep == ep && it.kind == "probe" }
    def child = c ? getChildDevice(childDni(ep)) : null
    if (!child) {
        log.warn "No humidity child device for endpoint ${ep}"
        return
    }
    String what = "${c.name} humidity"
    Integer raw = Integer.parseInt(valueHex, 16)
    if (raw == 0xFFFF) {  // invalid: the board has no value
        setFault(what, true)
        return
    }
    setFault(what, false)
    BigDecimal h = (raw / 100.0).setScale(1, BigDecimal.ROUND_HALF_UP)
    def current = child.currentValue("humidity")
    if (current != null && (current as BigDecimal) == h) {
        return
    }
    child.parse([[name: "humidity", value: h, unit: "%rh",
                  descriptionText: "${child.displayName} humidity is ${h}%"]])
}
