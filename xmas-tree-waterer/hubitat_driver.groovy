/*
 * ESP32-C6 Christmas tree stand water level sensor and refill pump (parent driver)
 *
 * For the tree-stand sketch, which exposes:
 *   - Analog Input (0x000C) on endpoint 0x0A: water level, 0-6 (wet level probes)
 *   - On/Off (0x0006), one endpoint per output:
 *       0x0B pump: on starts a refill; the board turns it off itself when the
 *            level reaches the maximum level, or on a fault. If the level is
 *            already there, or the lockout is on, the pump never starts and the
 *            board answers with Off.
 *       0x0C lockout: the board turns it on after a fault (top probe wet, refill
 *            too long, level not rising); turn it off to let the pump run again
 *   - Analog Output (0x000D), one endpoint per setting (see SETTINGS), written
 *     from the preferences when they're saved: 0x0D maximum level, 0x0E refill
 *     time limit, 0x0F rise timeout, 0x10 idle reading interval, 0x11 pumping
 *     reading interval. The board clamps each one to its range, keeps it in
 *     flash, and reports it back; a value that doesn't match the preference is
 *     logged as a warning.
 *
 * The water level and the maximum level are attributes of this device. The pump
 * and the lockout are children, using Hubitat's built-in "Generic Component
 * Switch" driver. CHILD_NAMES must list the outputs in the same order as
 * outputs[] in tree-stand.ino. Child labels are only set when a child is
 * created; use Reset Child Names to apply the names to existing children.
 *
 * As in the hot-tub driver, the board doesn't send attribute reports for On/Off.
 * Whenever an output changes, it sends an On/Off command from that output's
 * endpoint to the hub, and parse() turns it into the child's switch event.
 *
 *   - On/Off (0x0006) on endpoint 0x12: read now. Refresh sends it an On command,
 *     and the board reads the probes and reports the level.
 *   - Temperature Measurement (0x0402) on endpoint 0x13: the ESP32-C6's own chip
 *     temperature, a few degrees above the air in the box. It gives the device a
 *     standard attribute, so apps like Watchtower can pick it.
 *
 * The board reads the probes every "Idle reading interval" minutes while the pump
 * is off, on a short press of its BOOT button, and on Refresh.
 */

import hubitat.zigbee.zcl.DataType

metadata {
    definition(name: "ESP32-C6 Tree stand water level", namespace: "luisggpina", author: "Luis Pina") {
        capability "Configuration"
        capability "Refresh"
        capability "Sensor"
        capability "TemperatureMeasurement"
        attribute "waterLevel", "number"
        attribute "maxLevel", "number"
        command "resetChildNames"
    }
    preferences {
        input name: "maxLevelSetting", type: "enum", title: "Maximum level",
              description: "A refill stops when this many level probes are wet",
              options: ["1", "2", "3", "4", "5", "6"], defaultValue: "5"
        input name: "maxRunSetting", type: "number", title: "Refill time limit (seconds)",
              description: "A refill that runs longer stops and turns the lockout on",
              range: "10..3600", defaultValue: 300
        input name: "riseSetting", type: "number", title: "Rise timeout (seconds)",
              description: "A refill whose level doesn't go up for this long stops and turns the lockout on",
              range: "5..1800", defaultValue: 120
        input name: "readIdleSetting", type: "number", title: "Idle reading interval (minutes)",
              description: "How often the probes are read while the pump is off",
              range: "1..1440", defaultValue: 60
        input name: "readPumpSetting", type: "number", title: "Pumping reading interval (milliseconds)",
              description: "How often the probes are read during a refill; 0 reads continuously",
              range: "0..1000", defaultValue: 250
        input name: "logEnable", type: "bool", title: "Enable debug logging", defaultValue: true
    }
}

@groovy.transform.Field static final Integer LEVEL_ENDPOINT = 0x0A
@groovy.transform.Field static final Integer READ_NOW_ENDPOINT = 0x12
@groovy.transform.Field static final Integer TEMP_ENDPOINT = 0x13
// One Analog Output endpoint per setting, in the same order as settings[] in
// tree-stand.ino. attr: the attribute of this device that shows it, if any.
@groovy.transform.Field static final List<Map> SETTINGS = [
    [ep: 0x0D, pref: "maxLevelSetting", defaultValue: 5,   name: "maximum level", attr: "maxLevel"],
    [ep: 0x0E, pref: "maxRunSetting",   defaultValue: 300, name: "refill time limit"],
    [ep: 0x0F, pref: "riseSetting",     defaultValue: 120, name: "rise timeout"],
    [ep: 0x10, pref: "readIdleSetting", defaultValue: 60,  name: "idle reading interval"],
    [ep: 0x11, pref: "readPumpSetting", defaultValue: 250, name: "pumping reading interval"],
]
@groovy.transform.Field static final List<Integer> CHILD_ENDPOINTS = [0x0B, 0x0C]
@groovy.transform.Field static final List<String> CHILD_NAMES = ["pump", "lockout"]

void installed() {
    createChildren()
}

void updated() {
    createChildren()
    sendZigbee(writeSettings())
}

String childDni(Integer ep) {
    return "${device.id}-${ep}"
}

void createChildren() {
    CHILD_ENDPOINTS.eachWithIndex { Integer ep, int i ->
        String dni = childDni(ep)
        if (!getChildDevice(dni)) {
            String label = "${device.displayName} ${CHILD_NAMES[i]}"
            addChildDevice("hubitat", "Generic Component Switch", dni,
                           [name: label, label: label, isComponent: false])
        }
    }
}

void resetChildNames() {
    CHILD_ENDPOINTS.eachWithIndex { Integer ep, int i ->
        getChildDevice(childDni(ep))?.setLabel("${device.displayName} ${CHILD_NAMES[i]}")
    }
}

// The preference's value for a setting, or its default if it isn't set
Integer settingValue(Map s) {
    def v = settings[s.pref]
    return (v != null && v != "") ? (v as Integer) : (s.defaultValue as Integer)
}

// Write every setting to its Analog Output on the board, then read them back (the
// board clamps each one to its range and keeps it in flash).
List<String> writeSettings() {
    List<String> cmds = []
    SETTINGS.each { Map s ->
        Integer bits = Float.floatToIntBits(settingValue(s) as float)
        cmds += zigbee.writeAttribute(0x000D, 0x0055, DataType.FLOAT4, bits, [destEndpoint: s.ep])
    }
    cmds += "delay 500"
    SETTINGS.each { Map s ->
        cmds += zigbee.readAttribute(0x000D, 0x0055, [destEndpoint: s.ep])
    }
    return cmds
}

List<String> configure() {
    createChildren()
    List<String> cmds = []
    String levelHex = zigbee.convertToHexString(LEVEL_ENDPOINT, 2)

    // Bind the water level and the settings to the hub; the board sends its own
    // reports for them (no reporting configuration needed)
    cmds += "zdo bind 0x${device.deviceNetworkId} 0x${levelHex} 0x01 0x000C {${device.zigbeeId}} {}"
    cmds += "delay 200"
    String tempHex = zigbee.convertToHexString(TEMP_ENDPOINT, 2)
    cmds += "zdo bind 0x${device.deviceNetworkId} 0x${tempHex} 0x01 0x0402 {${device.zigbeeId}} {}"
    cmds += "delay 200"
    SETTINGS.each { Map s ->
        String epHex = zigbee.convertToHexString(s.ep, 2)
        cmds += "zdo bind 0x${device.deviceNetworkId} 0x${epHex} 0x01 0x000D {${device.zigbeeId}} {}"
        cmds += "delay 200"
    }

    CHILD_ENDPOINTS.each { Integer ep ->
        String epHex = zigbee.convertToHexString(ep, 2)
        // Bind this endpoint's on/off cluster to the hub
        cmds += "zdo bind 0x${device.deviceNetworkId} 0x${epHex} 0x01 0x0006 {${device.zigbeeId}} {}"
        cmds += "delay 200"
        // Don't report On/Off (a maximum interval of 0xFFFF turns reporting off): the
        // board sends On/Off commands instead (see the header comment)
        cmds += zigbee.configureReporting(0x0006, 0x0000, DataType.BOOLEAN, 0, 0xFFFF, null, [destEndpoint: ep])
    }
    cmds += writeSettings()
    cmds += refresh()
    return cmds
}

// Ask the board for a new reading (it reports the level), then read everything
List<String> refresh() {
    List<String> cmds = []
    String readNowHex = zigbee.convertToHexString(READ_NOW_ENDPOINT, 2)
    cmds += "he cmd 0x${device.deviceNetworkId} 0x${readNowHex} 0x0006 0x01 {}"
    cmds += "delay 1500"
    cmds += zigbee.readAttribute(0x000C, 0x0055, [destEndpoint: LEVEL_ENDPOINT])
    cmds += zigbee.readAttribute(0x0402, 0x0000, [destEndpoint: TEMP_ENDPOINT])
    SETTINGS.each { Map s ->
        cmds += zigbee.readAttribute(0x000D, 0x0055, [destEndpoint: s.ep])
    }
    CHILD_ENDPOINTS.each { Integer ep ->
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
    sendZigbee(zigbee.readAttribute(0x0006, 0x0000, [destEndpoint: childEndpoint(cd)]))
}

// Called by a child's On / Off buttons
void componentOn(cd) {
    outputCommand(childEndpoint(cd), true)
}

void componentOff(cd) {
    outputCommand(childEndpoint(cd), false)
}

void outputCommand(Integer ep, boolean on) {
    String epHex = zigbee.convertToHexString(ep, 2)
    String cmd = on ? "0x01" : "0x00"  // On/Off cluster commands: 0x01 = On, 0x00 = Off
    sendZigbee(["he cmd 0x${device.deviceNetworkId} 0x${epHex} 0x0006 ${cmd} {}",
                "delay 500"] +
               zigbee.readAttribute(0x0006, 0x0000, [destEndpoint: ep]))
}

void parse(String description) {
    Map d = zigbee.parseDescriptionAsMap(description)
    if (logEnable) log.debug "parse: ${d}"

    // On/Off commands the board sends whenever an output changes (see setOutput()
    // in tree-stand.ino): command 01 = on, 00 = off, from the output's endpoint.
    if (d?.clusterInt == 0x0006 && d?.isClusterSpecific && d?.command in ["00", "01"]) {
        handleSwitch(Integer.parseInt(d.sourceEndpoint, 16), d.command)
        return
    }

    String epHex = d?.endpoint ?: d?.sourceEndpoint
    if (!epHex || !d?.value) {
        return
    }
    if (d.clusterInt == 0x0006 && d.attrInt == 0x0000) {
        handleSwitch(Integer.parseInt(epHex, 16), d.value)
    } else if (d.clusterInt == 0x0402 && d.attrInt == 0x0000) {
        handleTemperature(d.value)
    } else if (d.clusterInt == 0x000C && d.attrInt == 0x0055) {
        handleLevel(toFloat(d.value))
    } else if (d.clusterInt == 0x000D && d.attrInt == 0x0055) {
        handleSetting(Integer.parseInt(epHex, 16), toFloat(d.value))
    }
}

// A single-precision float (Zigbee type 0x39), as the big-endian hex string
// parseDescriptionAsMap gives
Float toFloat(String valueHex) {
    return Float.intBitsToFloat(Long.parseLong(valueHex, 16).intValue())
}

void handleSwitch(Integer ep, String valueHex) {
    def child = getChildDevice(childDni(ep))
    if (!child) {
        log.warn "No child device for endpoint ${ep}"
        return
    }
    String value = (Integer.parseInt(valueHex, 16) != 0) ? "on" : "off"
    child.parse([[name: "switch", value: value,
                  descriptionText: "${child.displayName} was turned ${value}"]])
}

// The chip temperature, in hundredths of °C (Zigbee int16), shown in the hub's scale
void handleTemperature(String valueHex) {
    Integer raw = hexStrToSignedInt(valueHex)
    if (raw == -32768) {  // 0x8000 = invalid / no reading
        return
    }
    BigDecimal celsius = raw / 100.0
    String scale = location.temperatureScale
    BigDecimal t = (scale == "F") ? celsius * 9 / 5 + 32 : celsius
    t = t.setScale(1, BigDecimal.ROUND_HALF_UP)
    sendEvent(name: "temperature", value: t, unit: "°${scale}",
              descriptionText: "${device.displayName} chip temperature is ${t}°${scale}")
}

void handleLevel(Float value) {
    Integer level = Math.round(value) as Integer
    sendEvent(name: "waterLevel", value: level,
              descriptionText: "${device.displayName} water level is ${level}")
}

void handleSetting(Integer ep, Float value) {
    Map s = SETTINGS.find { it.ep == ep }
    if (!s) {
        log.warn "No setting for endpoint ${ep}"
        return
    }
    Integer v = Math.round(value) as Integer
    if (s.attr) {
        sendEvent(name: s.attr, value: v, descriptionText: "${device.displayName} ${s.name} is ${v}")
    }
    if (v != settingValue(s)) {
        log.warn "Board has ${s.name} ${v}, preference is ${settingValue(s)}; Save Preferences to send it again"
    } else if (logEnable) {
        log.debug "${s.name}: ${v}"
    }
}
