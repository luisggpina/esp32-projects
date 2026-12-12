/*
 * ESP32-C6 hot tub controller (parent driver)
 *
 * For the hot-tub sketch, which exposes:
 *   - Temperature Measurement (0x0402), one endpoint per probe role:
 *       0x0A outside, 0x0B water top, 0x0C water bottom, 0x0D heater outlet
 *   - On/Off (0x0006), one endpoint per output:
 *       0x0E big pump, 0x0F circulation pump, 0x10 heater, 0x11 screen,
 *       0x12 maintenance mode (pumps and heater stay off; see hot-tub.ino)
 *
 * Creates one child per endpoint, using Hubitat's built-in "Generic Component
 * Temperature Sensor" and "Generic Component Switch" drivers, and routes each
 * endpoint's reports to its child. PROBE_NAMES and RELAY_NAMES must list the
 * roles and outputs in the same order as probes[] and relays[] in hot-tub.ino.
 * Child labels are only set when a child is created; use Reset Child Names to
 * apply the names to existing children.
 *
 * The board doesn't send attribute reports for On/Off. Instead, whenever an
 * output changes (a command from here, a purge, a safety check, or rejoining),
 * it sends an On/Off command from that output's endpoint to the hub, and parse()
 * turns it into the child's switch event.
 *
 * The board sends the temperature reports itself, also straight to the hub (no
 * bindings): each probe on its own, when it changes, at least every 5 min, and all
 * of them when the board (re)joins. Only changed values become events.
 *
 * Settings: each preference in SETTINGS is an Analog Output (0x000D) on the board,
 * endpoints 0x13-0x1B, in the same order as settings[] in hot-tub.ino. Save
 * Preferences writes the ones that differ from what the board has; Configure writes
 * them all. The board rounds and clamps each value, keeps it in flash (so it
 * survives a power loss without the hub), and reports what it applied, which shows
 * up as the parent's attribute of the same name. If that differs from the
 * preference, a warning is logged.
 */

import hubitat.zigbee.zcl.DataType

metadata {
    definition(name: "ESP32-C6 Hot-Tub controller with DS18B20", namespace: "luisggpina", author: "Luis Pina") {
        capability "Configuration"
        capability "Refresh"
        capability "Sensor"
        command "resetChildNames"
        // The settings the board is using, as it reports them (see SETTINGS)
        attribute "purgeInterval", "number"
        attribute "purgeTime", "number"
        attribute "freezeOn", "number"
        attribute "freezeOff", "number"
        attribute "overTempOn", "number"
        attribute "overTempOff", "number"
        attribute "reportDelta", "number"
        attribute "reportMinInterval", "number"
        attribute "reportMaxInterval", "number"
    }
    preferences {
        SETTINGS.each { Map s ->
            input name: s.name, type: "decimal", title: s.title, description: s.description,
                  range: "${s.min}..${s.max}", defaultValue: s.def
        }
        input name: "logEnable", type: "bool", title: "Enable debug logging (turns itself off after 30 min)", defaultValue: false
    }
}

// One Analog Output endpoint per setting, in the same order as settings[] in
// hot-tub.ino (each on threshold right before its off threshold, so a write that
// moves both arrives in the right order). The preference and the parent's attribute
// share the name. The ranges match the board's, which clamps whatever it gets.
@groovy.transform.Field static final List<Map> SETTINGS = [
    [ep: 0x13, name: "purgeInterval", unit: "h", min: 1, max: 24, def: 4,
     title: "Purge interval (h)", description: "Run a pump that has been idle this long (1-24 h)"],
    [ep: 0x14, name: "purgeTime", unit: "s", min: 10, max: 300, def: 30,
     title: "Purge time (s)", description: "For this long (10-300 s)"],
    [ep: 0x15, name: "freezeOn", unit: "°F", min: 33, max: 50, def: 35,
     title: "Freeze protection on below (°F)", description: "Outside temperature (33-50 °F)"],
    [ep: 0x16, name: "freezeOff", unit: "°F", min: 33.5, max: 55, def: 36,
     title: "Freeze protection off above (°F)", description: "At least 0.5 °F above the on temperature (33.5-55 °F)"],
    [ep: 0x17, name: "overTempOn", unit: "°F", min: 80, max: 110, def: 110,
     title: "Over-temperature on at (°F)", description: "Water top temperature (80-110 °F)"],
    [ep: 0x18, name: "overTempOff", unit: "°F", min: 70, max: 109.5, def: 108,
     title: "Over-temperature off below (°F)", description: "At least 0.5 °F below the on temperature (70-109.5 °F)"],
    [ep: 0x19, name: "reportDelta", unit: "°F", min: 0.1, max: 5, def: 0.5,
     title: "Report a probe that changed by (°F)", description: "0.1-5 °F"],
    [ep: 0x1A, name: "reportMinInterval", unit: "s", min: 0, max: 600, def: 30,
     title: "Report each probe at most every (s)", description: "0 reports every reading (about every 2 s); 0-600 s"],
    [ep: 0x1B, name: "reportMaxInterval", unit: "s", min: 0, max: 3600, def: 300,
     title: "Report each probe at least every (s)", description: "Even if it didn't change; 0 turns this off; 0-3600 s"],
]

@groovy.transform.Field static final List<Integer> ENDPOINTS = [0x0A, 0x0B, 0x0C, 0x0D]
@groovy.transform.Field static final List<Integer> RELAY_ENDPOINTS = [0x0E, 0x0F, 0x10, 0x11, 0x12]
@groovy.transform.Field static final List<String> RELAY_NAMES = ["big pump", "circ pump", "heater", "screen", "maintenance"]
@groovy.transform.Field static final List<String> PROBE_NAMES = ["outside", "water top", "water bottom", "heater outlet"]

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
    ENDPOINTS.eachWithIndex { Integer ep, int i ->
        String dni = childDni(ep)
        if (!getChildDevice(dni)) {
            String label = "${device.displayName} ${PROBE_NAMES[i]}"
            addChildDevice("hubitat", "Generic Component Temperature Sensor", dni,
                           [name: label, label: label, isComponent: false])
        }
    }
    RELAY_ENDPOINTS.eachWithIndex { Integer ep, int i ->
        String dni = childDni(ep)
        if (!getChildDevice(dni)) {
            String label = "${device.displayName} ${RELAY_NAMES[i]}"
            addChildDevice("hubitat", "Generic Component Switch", dni,
                           [name: label, label: label, isComponent: false])
        }
    }
}

void resetChildNames() {
    ENDPOINTS.eachWithIndex { Integer ep, int i ->
        getChildDevice(childDni(ep))?.setLabel("${device.displayName} ${PROBE_NAMES[i]}")
    }
    RELAY_ENDPOINTS.eachWithIndex { Integer ep, int i ->
        getChildDevice(childDni(ep))?.setLabel("${device.displayName} ${RELAY_NAMES[i]}")
    }
}

// The board sends everything straight to the hub, so nothing needs binding, and
// nothing needs to be configured again after a power loss or a Zigbee network
// rebuild. Configure only turns off the stack's own reporting (a maximum interval
// of 0xFFFF turns reporting off), which older versions of this driver set up and
// which would send duplicates of the board's reports through any bindings left on
// the board. Running it again is harmless.
List<String> configure() {
    createChildren()
    List<String> cmds = []
    ENDPOINTS.each { Integer ep ->
        cmds += zigbee.configureReporting(0x0402, 0x0000, DataType.INT16, 0, 0xFFFF, null, [destEndpoint: ep])
    }
    RELAY_ENDPOINTS.each { Integer ep ->
        cmds += zigbee.configureReporting(0x0006, 0x0000, DataType.BOOLEAN, 0, 0xFFFF, null, [destEndpoint: ep])
    }
    cmds += writeSettings(true)
    cmds += refresh()
    return cmds
}

List<String> refresh() {
    List<String> cmds = []
    ENDPOINTS.each { Integer ep ->
        cmds += zigbee.readAttribute(0x0402, 0x0000, [destEndpoint: ep])
    }
    RELAY_ENDPOINTS.each { Integer ep ->
        cmds += zigbee.readAttribute(0x0006, 0x0000, [destEndpoint: ep])
    }
    SETTINGS.each { Map s ->
        cmds += zigbee.readAttribute(0x000D, 0x0055, [destEndpoint: s.ep])
    }
    return cmds
}

Integer childEndpoint(cd) {
    return cd.deviceNetworkId.tokenize('-').last() as Integer
}

void sendZigbee(List<String> cmds) {
    sendHubCommand(new hubitat.device.HubMultiAction(cmds, hubitat.device.Protocol.ZIGBEE))
}

// Called by a child's Refresh button
void componentRefresh(cd) {
    Integer ep = childEndpoint(cd)
    Integer cluster = (ep in RELAY_ENDPOINTS) ? 0x0006 : 0x0402
    sendZigbee(zigbee.readAttribute(cluster, 0x0000, [destEndpoint: ep]))
}

// Called by a relay child's On / Off buttons
void componentOn(cd) {
    relayCommand(childEndpoint(cd), true)
}

void componentOff(cd) {
    relayCommand(childEndpoint(cd), false)
}

void relayCommand(Integer ep, boolean on) {
    String epHex = zigbee.convertToHexString(ep, 2)
    String cmd = on ? "0x01" : "0x00"  // On/Off cluster commands: 0x01 = On, 0x00 = Off
    sendZigbee(["he cmd 0x${device.deviceNetworkId} 0x${epHex} 0x0006 ${cmd} {}",
                "delay 500"] +
               zigbee.readAttribute(0x0006, 0x0000, [destEndpoint: ep]))
}

void parse(String description) {
    Map d = zigbee.parseDescriptionAsMap(description)
    if (logEnable) log.debug "parse: ${d}"

    // On/Off commands the board sends whenever a relay changes (see setRelay() in
    // hot-tub.ino): command 01 = on, 00 = off, from the relay's endpoint.
    if (d?.clusterInt == 0x0006 && d?.isClusterSpecific && d?.command in ["00", "01"]) {
        handleSwitch(Integer.parseInt(d.sourceEndpoint, 16), d.command)
        return
    }

    // Attribute reports and read responses. (Write responses have no value.)
    String epHex = d?.endpoint ?: d?.sourceEndpoint
    if (!epHex || !d?.value) {
        return
    }
    Integer ep = Integer.parseInt(epHex, 16)
    if (d.clusterInt == 0x0402 && d.attrInt == 0x0000) {
        handleTemperature(ep, d.value)
    } else if (d.clusterInt == 0x0006 && d.attrInt == 0x0000) {
        handleSwitch(ep, d.value)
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
    BigDecimal want = settingValue(s)
    if (v.compareTo(want) != 0) {
        log.warn "${device.displayName}: the board has ${s.name} = ${v} ${s.unit}, the preference is ${want} " +
                 "(it was clamped to the allowed range, or hasn't been sent yet: Save Preferences sends it)"
    }
}

void handleSwitch(Integer ep, String valueHex) {
    def child = getChildDevice(childDni(ep))
    if (!child) {
        log.warn "No child device for endpoint ${ep}"
        return
    }
    String value = (Integer.parseInt(valueHex, 16) != 0) ? "on" : "off"
    // Pass on only changes. The board sends an On/Off command for every command it
    // gets, even one that changes nothing, and the hub would drop the repeated
    // event anyway, but the child would still log it.
    if (child.currentValue("switch") == value) {
        return
    }
    child.parse([[name: "switch", value: value,
                  descriptionText: "${child.displayName} was turned ${value}"]])
}

void handleTemperature(Integer ep, String valueHex) {
    def child = getChildDevice(childDni(ep))
    if (!child) {
        log.warn "No child device for endpoint ${ep}"
        return
    }
    Integer raw = hexStrToSignedInt(valueHex)
    if (raw == -32768) {  // 0x8000 = invalid / no reading
        return
    }
    BigDecimal celsius = raw / 100.0
    String scale = location.temperatureScale
    BigDecimal t = (scale == "F") ? celsius * 9 / 5 + 32 : celsius
    t = t.setScale(1, BigDecimal.ROUND_HALF_UP)
    // Pass on only changes (a heartbeat report usually repeats the last value)
    def current = child.currentValue("temperature")
    if (current != null && (current as BigDecimal) == t) {
        return
    }
    child.parse([[name: "temperature", value: t, unit: "°${scale}",
                  descriptionText: "${child.displayName} temperature is ${t}°${scale}"]])
}
