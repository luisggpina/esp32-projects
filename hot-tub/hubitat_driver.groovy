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
 */

import hubitat.zigbee.zcl.DataType

metadata {
    definition(name: "ESP32-C6 Hot-Tub controller with DS18B20", namespace: "luisggpina", author: "Luis Pina") {
        capability "Configuration"
        capability "Refresh"
        capability "Sensor"
        command "resetChildNames"
    }
    preferences {
        input name: "logEnable", type: "bool", title: "Enable debug logging (turns itself off after 30 min)", defaultValue: false
    }
}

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

    String epHex = d?.endpoint ?: d?.sourceEndpoint
    if (!epHex || d?.attrInt != 0x0000 || !d?.value) {
        return
    }
    if (d.clusterInt == 0x0402) {
        handleTemperature(Integer.parseInt(epHex, 16), d.value)
    } else if (d.clusterInt == 0x0006) {
        handleSwitch(Integer.parseInt(epHex, 16), d.value)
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
