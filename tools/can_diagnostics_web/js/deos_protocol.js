/**
 * DEOS Protocol v1.2 — Canonical Lookup Tables, CRC-16, UART Framing Parser,
 * Universal Frame Decoder, and Packed Little-Endian Payload Decoders.
 *
 * Mirrors:
 *   - lib/deos_protocol/include/deos/deos_icd.h
 *   - lib/deos_protocol/include/deos/deos_types.h
 *   - lib/deos_protocol/src/deos_frame.c
 *   - apps/diagnosis_control_node/src/main.c
 *   - apps/diagnosis_active_node/src/main.c
 */

export const UART_MAGIC_1 = 0xAA;
export const UART_MAGIC_2 = 0x55;
export const BRIDGE_FLAG_NONE = 0x00;
export const BRIDGE_FLAG_ACK_REQ = 0x01;
export const BRIDGE_FLAG_IS_ACK = 0x02;
export const BRIDGE_MAX_PAYLOAD_LEN = 100;
export const DEOS_UNIVERSAL_HEADER_SIZE = 9;
export const DEOS_MAX_PAYLOAD_LEN = 60;
export const DEOS_PROTOCOL_VERSION = 0x20;

export const PRIORITIES = {
  0: { name: 'EMERGENCY', short: 'EMERG', level: 'critical' },
  1: { name: 'CRITICAL_CONTROL', short: 'CRIT', level: 'danger' },
  2: { name: 'CONTROL', short: 'CTRL', level: 'warn' },
  3: { name: 'STATUS', short: 'STAT', level: 'info' },
  4: { name: 'SERVICE', short: 'SVC', level: 'accent' },
  5: { name: 'NETWORK', short: 'NET', level: 'muted' },
  6: { name: 'LOW', short: 'LOW', level: 'muted' },
  7: { name: 'BACKGROUND', short: 'BG', level: 'muted' },
};

export const NODES = {
  0x00: 'INVALID',
  0x01: 'MAIN_STM32',
  0x02: 'GROUND_CONTROL',
  0x03: 'ROS_BRIDGE',
  0x10: 'TRACTION',
  0x11: 'STEERING',
  0x12: 'BRAKE',
  0x13: 'IMU',
  0x20: 'BMS_MAIN',
  0x21: 'BMS_AUX',
  0x22: 'BMS_GATEWAY',
  0xF0: 'DIAG_TOOL',
  0xFE: 'CAN_BROADCAST',
  0xFF: 'GLOBAL_BROADCAST',
};

export const CLASSES = {
  0x0: 'SETPOINT',
  0x1: 'COMMAND',
  0x2: 'EVENT',
  0x3: 'STATUS',
  0x4: 'REQUEST',
  0x5: 'RESPONSE',
};

export const SERVICES = {
  0x00: 'SYSTEM',
  0x01: 'DIAGNOSTIC',
  0x02: 'CALIBRATION',
  0x03: 'PARAMETERS',
  0x04: 'MOTION',
  0x05: 'TRACTION',
  0x06: 'STEERING',
  0x07: 'BRAKE',
  0x08: 'BMS',
  0x09: 'IMU',
  0x0A: 'LIGHTING',
  0x0B: 'OTA',
};

export const COMMANDS = {
  0x00: {
    0x01: 'STATE',
    0x02: 'MODE',
    0x03: 'NODE_INFO',
    0x04: 'HEARTBEAT',
    0x05: 'PING',
    0x06: 'SUBSCRIBE',
    0x07: 'UNSUBSCRIBE',
  },
  0x01: {
    0x01: 'DTC',
    0x02: 'CLEAR_DTCS',
    0x03: 'NET_STATS',
  },
  0x02: {
    0x01: 'STATUS',
    0x02: 'START',
    0x03: 'ABORT',
    0x04: 'SAVE_RESULT',
    0x05: 'CLEAR_RESULT',
  },
  0x03: {
    0x01: 'READ',
    0x02: 'WRITE',
    0x03: 'SAVE',
    0x04: 'RESTORE_DEFAULTS',
  },
  0x04: {
    0x01: 'CMD_VEL',
    0x02: 'LINEAR_VEL',
    0x03: 'ANGULAR_VEL',
    0x04: 'STEERING_ANGLE',
    0x05: 'BRAKE',
  },
  0x05: {
    0x01: 'STATUS',
    0x02: 'SET_TORQUE_LIMIT',
  },
  0x06: {
    0x01: 'STATUS',
  },
  0x07: {
    0x01: 'STATUS',
    0x02: 'SET_PARK',
  },
  0x08: {
    0x01: 'STATUS',
    0x02: 'CELL_VOLTAGES',
    0x03: 'TEMPERATURES',
    0x04: 'BALANCING',
  },
  0x09: {
    0x01: 'ALL_DATA',
    0x02: 'ACCEL',
    0x03: 'GYRO',
    0x04: 'MAG',
  },
  0x0A: {
    0x01: 'STATUS',
    0x02: 'SET_LIGHT',
  },
  0x0B: {
    0x01: 'STATUS',
    0x02: 'BEGIN',
    0x03: 'DATA',
    0x04: 'FINISH',
    0x05: 'REBOOT',
    0x06: 'CONFIRM',
    0x07: 'ABORT',
  },
};

export const OTA_MAX_CHUNK_DATA = 52;
export const OTA_STATUS_FLAG_CONFIRMED = 1 << 0;
export const OTA_STATUS_FLAG_UPGRADE_PENDING = 1 << 1;
export const OTA_STATUS_FLAG_ENABLED = 1 << 2;
export const OTA_BEGIN_FLAG_PERMANENT = 1 << 0;

export const OTA_STATES = {
  0: 'IDLE',
  1: 'ERASING',
  2: 'RECEIVING',
  3: 'VERIFYING',
  4: 'READY_TO_REBOOT',
  5: 'ERROR',
};

export const OTA_ERRORS = {
  0: 'NONE',
  1: 'BAD_STATE',
  2: 'BAD_TARGET',
  3: 'TOO_LARGE',
  4: 'CRC_MISMATCH',
  5: 'OFFSET_MISMATCH',
  6: 'FLASH_ERROR',
  7: 'HASH_MISMATCH',
  8: 'BAD_HEADER',
  9: 'GUARD_REJECTED',
  10: 'ABORTED',
};

export const STATES = {
  0x00: 'INIT',
  0x01: 'STANDBY',
  0x02: 'READY',
  0x03: 'ACTIVE',
  0x04: 'CALIBRATING',
  0x05: 'SAFE',
  0x06: 'FAULT',
  0xFF: 'UNKNOWN',
};

export const MODES = {
  0x00: 'MANUAL',
  0x01: 'AUTONOMOUS',
  0x02: 'SERVICE',
  0x03: 'TEST',
  0xFF: 'UNKNOWN',
};

export const HW_TYPES = {
  0x00: 'UNKNOWN',
  0x01: 'STM32H5',
  0x02: 'STM32F4',
  0x03: 'LINUX_PC',
  0x04: 'ESP32',
};

export const RESULT_CODES = {
  0x00: 'SUCCESS',
  0x01: 'UNSUPPORTED',
  0x02: 'INVALID_PARAMETER',
  0x03: 'OUT_OF_RANGE',
  0x04: 'NOT_ALLOWED',
  0x05: 'BUSY',
  0x06: 'NOT_READY',
  0x07: 'INTERNAL_ERROR',
};

export const TRANSPORTS = {
  0x00: 'LOCAL',
  0x01: 'CAN_FD',
  0x02: 'ETH_ROS_BRIDGE',
  0x03: 'UART_LORA',
  0x04: 'USB_CDC',
  0xFF: 'END_OF_LIST',
};

export const LIGHT_IDS = {
  0x01: 'HEADLIGHT',
  0x02: 'BRAKE',
  0x03: 'TURN_LEFT',
  0x04: 'TURN_RIGHT',
  0x05: 'HAZARD',
  0xFF: 'ALL',
};

export const LIGHT_STATES = {
  0x00: 'OFF',
  0x01: 'ON',
  0x02: 'BLINKING',
  0x03: 'FAULT',
};

export const CAL_ROUTINES = {
  0x00: 'ALL_AUTO',
  0x10: 'TRACTION_THROTTLE_ZERO',
  0x11: 'TRACTION_WHEEL_CIRCUM',
  0x20: 'STEERING_ZERO_CENTER',
  0x21: 'STEERING_ENDSTOPS',
  0x30: 'BRAKE_TARE',
  0x31: 'BRAKE_KISS_POINT',
  0x32: 'BRAKE_FULL',
  0x40: 'IMU_STATIC_BIAS',
  0x41: 'IMU_MAG_HARD_IRON',
};

export const CAL_STATES = {
  0x00: 'IDLE',
  0x01: 'IN_PROGRESS',
  0x02: 'WAITING_OPERATOR',
  0x03: 'COMPLETED_UNSAVED',
  0x04: 'SAVED',
  0x05: 'ABORTED',
  0x06: 'FAILED',
};

export const FAULT_SEVERITIES = {
  0x01: 'INFO',
  0x02: 'WARNING',
  0x03: 'ERROR',
  0x04: 'CRITICAL',
};

export const FAULT_STATES = {
  0x00: 'INACTIVE',
  0x01: 'ACTIVE',
  0x02: 'LATCHED',
};

export const FAULT_IDS = {
  0x0000: 'DEOS_DTC_ID_END_OF_LIST',
  0x0001: 'DEOS_DTC_INTERNAL_SOFTWARE_ERROR',
  0x0002: 'DEOS_DTC_WATCHDOG_RESET',
  0x0003: 'DEOS_DTC_INVALID_CONFIGURATION',
  0x0004: 'DEOS_DTC_COMMUNICATION_TIMEOUT',
  0x0005: 'DEOS_DTC_LOCAL_STORAGE_ERROR',
  0x0006: 'DEOS_DTC_ESTOP_TRIGGERED',
  0x0007: 'DEOS_DTC_MEMORY_ALLOCATION_FAILED',
  0x0008: 'DEOS_DTC_WATCHDOG_INIT_FAILED',
  0x0009: 'DEOS_DTC_ESTOP_HARDWARE_FAULT',
  0x000A: 'DEOS_DTC_AUTONOMY_TIMEOUT',
  0x000B: 'DEOS_DTC_STATE_TRANSITION_REJECTED',
  0x0010: 'DEOS_DTC_SUB_TABLE_FULL',
  0x0011: 'DEOS_DTC_SUB_BROADCAST_REJECTED',
  0x0012: 'DEOS_DTC_SUB_MALFORMED_PAYLOAD',
  0x0013: 'DEOS_DTC_SUB_HANDLER_NOT_FOUND',
  0x0014: 'DEOS_DTC_SUB_DISPATCH_FAILED',
  0x0020: 'DEOS_DTC_ROUTER_NO_POLICY',
  0x0021: 'DEOS_DTC_ROUTER_UNMAPPED_ROUTE',
  0x0022: 'DEOS_DTC_ROUTER_TRP_UNAVAILABLE',
  0x0023: 'DEOS_DTC_ROUTER_LOOPBACK_DETECTED',
  0x0024: 'DEOS_DTC_ROUTER_QUEUE_FULL',
  0x0025: 'DEOS_DTC_ROUTER_SOURCE_SPOOFING',
  0x0026: 'DEOS_DTC_ROUTER_ACCESS_DENIED',
  0x0027: 'DEOS_DTC_ROUTER_EMERGENCY_TX_FAILED',
  0x0030: 'DEOS_DTC_PROTOCOL_VERSION_MISMATCH',
  0x0031: 'DEOS_DTC_FRAME_HEADER_TOO_SHORT',
  0x0032: 'DEOS_DTC_PAYLOAD_TOO_LARGE',
  0x0033: 'DEOS_DTC_FRAME_CRC_MISMATCH',
  0x0034: 'DEOS_DTC_FRAME_DECODE_FAILED',
  0x0040: 'DEOS_DTC_CAN_DEV_NOT_READY',
  0x0041: 'DEOS_DTC_CAN_MODE_NOT_SUPPORTED',
  0x0042: 'DEOS_DTC_CAN_FILTER_INSTALL_FAILED',
  0x0043: 'DEOS_DTC_CAN_RX_QUEUE_FULL',
  0x0044: 'DEOS_DTC_CAN_TX_QUEUE_FULL',
  0x0045: 'DEOS_DTC_CAN_TX_SEND_FAILED',
  0x0046: 'DEOS_DTC_CAN_FRAME_DECODE_ERR',
  0x0047: 'DEOS_DTC_CAN_BUS_OFF',
  0x0048: 'DEOS_DTC_CAN_EMERG_TX_QUEUE_FULL',
  0x0060: 'DEOS_DTC_LORA_DEV_NOT_READY',
  0x0061: 'DEOS_DTC_LORA_TX_QUEUE_FULL',
  0x0062: 'DEOS_DTC_LORA_RX_BUFFER_OVERFLOW',
  0x0063: 'DEOS_DTC_LORA_CRC_MISMATCH',
  0x0064: 'DEOS_DTC_LORA_FRAME_MALFORMED',
  0x0065: 'DEOS_DTC_LORA_ACK_TIMEOUT',
  0x0066: 'DEOS_DTC_LORA_UART_HW_ERR',
  0x0067: 'DEOS_DTC_LORA_AUX_NOT_READY',
  0x0080: 'DEOS_DTC_ETH_LINK_DOWN',
  0x0081: 'DEOS_DTC_ETH_SOCKET_CREATE_FAILED',
  0x0082: 'DEOS_DTC_ETH_SOCKET_BIND_FAILED',
  0x0083: 'DEOS_DTC_ETH_TX_QUEUE_FULL',
  0x0084: 'DEOS_DTC_ETH_TX_SEND_FAILED',
  0x0085: 'DEOS_DTC_ETH_CLIENT_DISCONNECTED',
  0x0086: 'DEOS_DTC_ETH_FRAME_DECODE_ERR',
  0x0087: 'DEOS_DTC_ETH_RX_RECV_FAILED',
  0x00A0: 'DEOS_DTC_DISPATCH_TABLE_FULL',
  0x00A1: 'DEOS_DTC_DISPATCH_DUPLICATE_HANDLER',
  0x00A2: 'DEOS_DTC_DISPATCH_HANDLER_NOT_FOUND',
  0x00B0: 'DEOS_DTC_ECU_TIMEOUT_TRACTION',
  0x00B1: 'DEOS_DTC_ECU_TIMEOUT_STEERING',
  0x00B2: 'DEOS_DTC_ECU_TIMEOUT_BRAKE',
  0x00B3: 'DEOS_DTC_ECU_TIMEOUT_BMS_MAIN',
  0x00B4: 'DEOS_DTC_ECU_TIMEOUT_BMS_AUX',
  0x00B5: 'DEOS_DTC_AUTONOMY_LINK_ABSENT',
  0x00B6: 'DEOS_DTC_AUTONOMY_CMD_IN_MANUAL',
  0x00B7: 'DEOS_DTC_ARMING_BLOCKED_ECU_NOT_READY',
  0x00B8: 'DEOS_DTC_REMOTE_ECU_FAULT_ESCALATION',
  0x00B9: 'DEOS_DTC_REMOTE_ESTOP_ESCALATION',
  0x00BA: 'DEOS_DTC_ECU_SUBSCRIBE_REJECTED',
  0x00BB: 'DEOS_DTC_MODE_CHANGE_REJECTED',
  0x0100: 'DEOS_DTC_TRACTION_CMD_TIMEOUT',
  0x0101: 'DEOS_DTC_TRACTION_INVERTER_FAULT',
  0x0102: 'DEOS_DTC_TRACTION_OVERCURRENT',
  0x0103: 'DEOS_DTC_TRACTION_MOTOR_OVERTEMP',
  0x0104: 'DEOS_DTC_TRACTION_INVERTER_OVERTEMP',
  0x0105: 'DEOS_DTC_TRACTION_SPEED_SENSOR_FAULT',
  0x0106: 'DEOS_DTC_TRACTION_GEAR_MISMATCH',
  0x0200: 'DEOS_DTC_STEERING_ENCODER_NOT_READY',
  0x0201: 'DEOS_DTC_STEERING_HALL_NOT_READY',
  0x0202: 'DEOS_DTC_STEERING_CPR_MISMATCH',
  0x0203: 'DEOS_DTC_STEERING_CMD_TIMEOUT',
  0x0204: 'DEOS_DTC_STEERING_MOTOR_NOT_READY',
  0x0205: 'DEOS_DTC_STEERING_OVERCURRENT',
  0x0300: 'DEOS_DTC_BRAKE_CMD_TIMEOUT',
  0x0301: 'DEOS_DTC_BRAKE_PRESSURE_SENSOR_FAULT',
  0x0302: 'DEOS_DTC_BRAKE_ACTUATOR_STALL',
  0x0303: 'DEOS_DTC_BRAKE_OVERCURRENT',
  0x0304: 'DEOS_DTC_BRAKE_ENDSTOP_FAULT',
  0x0305: 'DEOS_DTC_BRAKE_LOW_PRESSURE',
  0x0400: 'DEOS_DTC_BMS_PACK_OVERVOLTAGE',
  0x0401: 'DEOS_DTC_BMS_PACK_UNDERVOLTAGE',
  0x0402: 'DEOS_DTC_BMS_CHARGE_OVERCURRENT',
  0x0403: 'DEOS_DTC_BMS_DISCHARGE_OVERCURRENT',
  0x0404: 'DEOS_DTC_BMS_OVERTEMPERATURE',
  0x0405: 'DEOS_DTC_BMS_UNDERTEMPERATURE',
  0x0406: 'DEOS_DTC_BMS_CELL_IMBALANCE',
  0x0407: 'DEOS_DTC_BMS_INTERNAL_ERROR',
  0x0408: 'DEOS_DTC_BMS_INVALID_MEASUREMENT',
  0x0500: 'DEOS_DTC_GW_MAIN_COMM_LOST',
  0x0501: 'DEOS_DTC_GW_AUX_COMM_LOST',
  0x0502: 'DEOS_DTC_GW_CAN_BUS_OFF',
  0x0503: 'DEOS_DTC_GW_FD_BUS_OFF',
  0x0504: 'DEOS_DTC_GW_INVALID_FRAME',
  0x0505: 'DEOS_DTC_GW_PROTOCOL_ERROR',
  0x0600: 'DEOS_DTC_IMU_I2C_BUS_ERROR',
  0x0601: 'DEOS_DTC_IMU_ACCEL_NOT_FOUND',
  0x0602: 'DEOS_DTC_IMU_GYRO_NOT_FOUND',
  0x0603: 'DEOS_DTC_IMU_MAG_NOT_FOUND',
  0x0604: 'DEOS_DTC_IMU_READ_FAILED',
  0x0700: 'DEOS_DTC_LIGHTING_GPIO_INIT_FAILED',
  0x0701: 'DEOS_DTC_LIGHTING_OPEN_LOAD',
  0x0702: 'DEOS_DTC_LIGHTING_SHORT_CIRCUIT',
  0x0800: 'DEOS_DTC_CAL_PRECONDITION_FAILED',
  0x0801: 'DEOS_DTC_CAL_TIMEOUT',
  0x0802: 'DEOS_DTC_CAL_SENSOR_NOISE',
  0x0803: 'DEOS_DTC_CAL_ENDSTOP_NOT_FOUND',
  0x0804: 'DEOS_DTC_CAL_OVERCURRENT',
  0x0805: 'DEOS_DTC_CAL_STORAGE_ERROR',
  0x0806: 'DEOS_DTC_CAL_DATA_CORRUPT',
  0x0807: 'DEOS_DTC_CAL_UNCALIBRATED',
  0x0900: 'DEOS_DTC_OTA_SESSION_REJECTED',
  0x0901: 'DEOS_DTC_OTA_CHUNK_CRC_ERR',
  0x0902: 'DEOS_DTC_OTA_FLASH_WRITE_ERR',
  0x0903: 'DEOS_DTC_OTA_INTEGRITY_FAILED',
  0x0904: 'DEOS_DTC_OTA_BAD_OFFSET',
  0x0905: 'DEOS_DTC_OTA_ROLLBACK_DETECTED',
};

export function hex(val, width = 2) {
  return '0x' + (val >>> 0).toString(16).toUpperCase().padStart(width, '0');
}

export function bytesToHex(bytes) {
  let out = '';
  for (let i = 0; i < bytes.length; i++) {
    if (i > 0) out += ' ';
    out += bytes[i].toString(16).toUpperCase().padStart(2, '0');
  }
  return out;
}

export function nodeName(id) {
  return NODES[id] ?? `NODE_${hex(id)}`;
}

export function serviceName(id) {
  return SERVICES[id] ?? `SVC_${hex(id)}`;
}

export function className(id) {
  return CLASSES[id] ?? `CLS_${hex(id, 1)}`;
}

export function priorityInfo(id) {
  return PRIORITIES[id] ?? { name: `PRIO_${id}`, short: `P${id}`, level: 'muted' };
}

export function commandName(serviceId, cmdId) {
  return COMMANDS[serviceId]?.[cmdId] ?? `CMD_${hex(cmdId)}`;
}

export function faultName(faultId) {
  return FAULT_IDS[faultId] ?? `FAULT_${hex(faultId, 4)}`;
}

export function stateName(stateId) {
  return STATES[stateId] ?? `STATE_${hex(stateId)}`;
}

export function modeName(modeId) {
  return MODES[modeId] ?? `MODE_${hex(modeId)}`;
}

/**
 * CRC-16/CCITT-FALSE (poly 0x1021, MSB-first, no reflection).
 * Matches Zephyr crc16_itu_t(0xFFFF, ...), uart_lora.cpp, and listener_only.py.
 */
export function crc16CcittFalse(seed, bytes) {
  let crc = seed & 0xFFFF;
  for (let i = 0; i < bytes.length; i++) {
    crc ^= (bytes[i] & 0xFF) << 8;
    for (let bit = 0; bit < 8; bit++) {
      if (crc & 0x8000) {
        crc = ((crc << 1) ^ 0x1021) & 0xFFFF;
      } else {
        crc = (crc << 1) & 0xFFFF;
      }
    }
  }
  return crc;
}

/**
 * Zephyr crc16_ccitt(0xFFFF, ...) (reflected poly 0x8408 / ITU-T V.41 LSB-first).
 * Matches apps/diagnosis_control_node/src/main.c and apps/dummy_uart/src/main.c.
 */
export function crc16ZephyrCcitt(seed, bytes) {
  let crc = seed & 0xFFFF;
  for (let i = 0; i < bytes.length; i++) {
    const e = (crc ^ bytes[i]) & 0xFF;
    const f = (e ^ (e << 4)) & 0xFF;
    crc = ((crc >> 8) ^ (f << 8) ^ (f << 3) ^ (f >> 4)) & 0xFFFF;
  }
  return crc;
}

/**
 * Encode a DEOS message object into a 9+N byte Universal Frame.
 */
export function encodeUniversalFrame(msg) {
  const payload = msg.payload instanceof Uint8Array ? msg.payload : new Uint8Array(msg.payload || []);
  const out = new Uint8Array(DEOS_UNIVERSAL_HEADER_SIZE + payload.length);
  out[0] = msg.destination & 0xFF;
  out[1] = msg.source & 0xFF;
  out[2] = msg.priority & 0xFF;
  out[3] = (msg.version ?? DEOS_PROTOCOL_VERSION) & 0xFF;
  out[4] = msg.messageClass & 0xFF;
  out[5] = msg.service & 0xFF;
  out[6] = msg.command & 0xFF;
  out[7] = msg.sequence & 0xFF;
  out[8] = payload.length & 0xFF;
  out.set(payload, 9);
  return out;
}

/**
 * Encode SYSTEM/SUBSCRIBE (0x0A) request payload (6 bytes LE):
 * [target_service: u8][target_command: u8][interval_ms: u16 LE][lease_ttl_s: u16 LE]
 */
export function encodeSubscribePayload({ targetService, targetCommand, intervalMs, leaseTtlS = 0 }) {
  const buf = new ArrayBuffer(6);
  const dv = new DataView(buf);
  dv.setUint8(0, targetService & 0xFF);
  dv.setUint8(1, targetCommand & 0xFF);
  dv.setUint16(2, intervalMs & 0xFFFF, true);
  dv.setUint16(4, leaseTtlS & 0xFFFF, true);
  return new Uint8Array(buf);
}

/**
 * Encode SYSTEM/UNSUBSCRIBE (0x0B) request payload (2 bytes):
 * [target_service: u8][target_command: u8]
 */
export function encodeUnsubscribePayload({ targetService, targetCommand }) {
  return new Uint8Array([targetService & 0xFF, targetCommand & 0xFF]);
}

/**
 * Wrap a Universal Frame (or ACK payload) in the DEOS Linker / STM32 bridge L2 envelope:
 * [0xAA][0x55][Flag: 1B][Length: 1B][Payload: Length B][crc_lo][crc_hi]
 * where crc = crc16_itu_t(0xFFFF, [Flag, Length, Payload], 2 + Length) (little-endian).
 */
export function wrapUartFrame(universalBytes, crcVariant = 'ccitt-false', flag = BRIDGE_FLAG_NONE) {
  const len = universalBytes.length & 0xFF;
  const body = new Uint8Array(2 + len);
  body[0] = flag & 0xFF;
  body[1] = len;
  body.set(universalBytes.subarray(0, len), 2);

  const crcFn = crcVariant === 'zephyr' ? crc16ZephyrCcitt : crc16CcittFalse;
  const crc = crcFn(0xFFFF, body);

  const wire = new Uint8Array(2 + body.length + 2);
  wire[0] = UART_MAGIC_1;
  wire[1] = UART_MAGIC_2;
  wire.set(body, 2);
  wire[2 + body.length] = crc & 0xFF;
  wire[2 + body.length + 1] = (crc >> 8) & 0xFF;
  return wire;
}

/**
 * Create a DEOS Linker / LoRa L2 ACK packet (Flag=0x02, Length=0x02).
 */
export function createAckFrame(ackedCrc, crcVariant = 'ccitt-false') {
  const payload = new Uint8Array([ackedCrc & 0xFF, (ackedCrc >> 8) & 0xFF]);
  return wrapUartFrame(payload, crcVariant, BRIDGE_FLAG_IS_ACK);
}

/**
 * Decode a 9+N byte Universal DEOS Frame.
 */
export function decodeUniversalFrame(bytes) {
  if (bytes.length < DEOS_UNIVERSAL_HEADER_SIZE) {
    return { error: `Frame too short (${bytes.length}B < 9B)` };
  }
  const payloadLen = bytes[8];
  if (payloadLen > DEOS_MAX_PAYLOAD_LEN) {
    return { error: `Payload exceeds max (${payloadLen}B > ${DEOS_MAX_PAYLOAD_LEN}B)` };
  }
  if (DEOS_UNIVERSAL_HEADER_SIZE + payloadLen !== bytes.length) {
    return { error: `Length mismatch (header=${payloadLen}B, actual=${bytes.length - 9}B)` };
  }

  const payload = bytes.slice(9, 9 + payloadLen);
  const msg = {
    destination: bytes[0],
    source: bytes[1],
    priority: bytes[2],
    version: bytes[3],
    messageClass: bytes[4],
    service: bytes[5],
    command: bytes[6],
    sequence: bytes[7],
    payloadLen,
    payload,
  };
  msg.decoded = decodePayload(msg);
  return { msg };
}

/**
 * Decode known packed little-endian DEOS payloads from deos_types.h.
 */
export function decodePayload(msg) {
  const { service, command, messageClass, payload, payloadLen } = msg;
  const dv = new DataView(payload.buffer, payload.byteOffset, payloadLen);
  const isResp = messageClass === 0x5;
  const isStatus = messageClass === 0x3;
  const bodyOff = isResp ? 1 : 0;
  const bodyLen = isResp ? Math.max(0, payloadLen - 1) : payloadLen;
  const respOk = !isResp || (payloadLen >= 1 && dv.getUint8(0) === 0x00);

  // SYSTEM (0x00)
  if (service === 0x00) {
    if (command === 0x04 && payloadLen >= 1) {
      const state = dv.getUint8(0);
      return {
        kind: 'heartbeat',
        summary: `State: ${stateName(state)}`,
        fields: { current_state: stateName(state) },
        rawValues: { state },
      };
    }
    if (command === 0x01 && payloadLen >= 1) {
      if (isResp && payloadLen >= 2) {
        const res = RESULT_CODES[dv.getUint8(0)] ?? hex(dv.getUint8(0));
        const st = stateName(dv.getUint8(1));
        return { kind: 'state_resp', summary: `${res} -> ${st}`, fields: { result: res, state: st } };
      }
      const st = stateName(dv.getUint8(0));
      return { kind: 'state', summary: `State: ${st}`, fields: { state: st }, rawValues: { state: dv.getUint8(0) } };
    }
    if (command === 0x02 && payloadLen >= 1) {
      if (isResp && payloadLen >= 2) {
        const res = RESULT_CODES[dv.getUint8(0)] ?? hex(dv.getUint8(0));
        const md = modeName(dv.getUint8(1));
        return { kind: 'mode', summary: `${res} -> ${md}`, fields: { result: res, mode: md } };
      }
      const md = modeName(dv.getUint8(0));
      return { kind: 'mode', summary: `Mode: ${md}`, fields: { mode: md } };
    }
    if (command === 0x03 && isResp && payloadLen >= 20) {
      const result = RESULT_CODES[dv.getUint8(0)] ?? hex(dv.getUint8(0));
      const nid = nodeName(dv.getUint8(1));
      const hw = HW_TYPES[dv.getUint8(2)] ?? hex(dv.getUint8(2));
      const proto = hex(dv.getUint8(3));
      const fw = `${dv.getUint8(4)}.${dv.getUint8(5)}.${dv.getUint8(6)}`;
      const git = dv.getUint32(8, true).toString(16).padStart(8, '0');
      const svcMask = hex(dv.getUint32(12, true), 8);
      const uptime = dv.getUint32(16, true);
      return {
        kind: 'node_info',
        summary: `${nid} (${hw}) FW v${fw} up ${uptime}s`,
        fields: { result, node: nid, hardware: hw, protocol: proto, firmware: `v${fw}`, git_hash: git, services_mask: svcMask, uptime: `${uptime} s` },
      };
    }
    if (command === 0x05) {
      if (isResp && payloadLen >= 5) {
        const res = RESULT_CODES[dv.getUint8(0)] ?? hex(dv.getUint8(0));
        const pingId = dv.getUint32(1, true);
        return { kind: 'pingpong', summary: `PING Reply (${res}, id=${pingId})`, fields: { result: res, ping_id: `${pingId}` } };
      }
      if (payloadLen >= 4) {
        const pingId = dv.getUint32(0, true);
        return { kind: 'pingpong', summary: `PING Req (id=${pingId})`, fields: { ping_id: `${pingId}` } };
      }
    }
    if (command === 0x06) {
      if (isResp && payloadLen >= 5) {
        const resultCode = dv.getUint8(0);
        const result = RESULT_CODES[resultCode] ?? hex(resultCode);
        const targetService = dv.getUint8(1);
        const targetCommand = dv.getUint8(2);
        const actualIntervalMs = dv.getUint16(3, true);
        const svc = serviceName(targetService);
        const cmd = commandName(targetService, targetCommand);
        return {
          kind: 'subscribe_resp',
          summary: `${result} ${svc}/${cmd} @ ${actualIntervalMs === 0xFFFF ? 'On-Change' : `${actualIntervalMs} ms`}`,
          fields: {
            result,
            target_service: `${svc} (${hex(targetService)})`,
            target_command: `${cmd} (${hex(targetCommand)})`,
            actual_interval: actualIntervalMs === 0xFFFF ? '0xFFFF (On-Change)' : `${actualIntervalMs} ms`,
          },
          rawValues: { resultCode, result, targetService, targetCommand, actualIntervalMs },
        };
      }
      if (payloadLen >= 6) {
        const targetService = dv.getUint8(0);
        const targetCommand = dv.getUint8(1);
        const intervalMs = dv.getUint16(2, true);
        const leaseTtlS = dv.getUint16(4, true);
        const svc = serviceName(targetService);
        const cmd = commandName(targetService, targetCommand);
        return {
          kind: 'subscribe_req',
          summary: `Sub ${svc}/${cmd} @ ${intervalMs === 0xFFFF ? 'On-Change' : `${intervalMs} ms`} (TTL ${leaseTtlS}s)`,
          fields: {
            target_service: `${svc} (${hex(targetService)})`,
            target_command: `${cmd} (${hex(targetCommand)})`,
            interval: intervalMs === 0xFFFF ? '0xFFFF (On-Change)' : `${intervalMs} ms`,
            lease_ttl: leaseTtlS === 0 ? 'Infinite (0s)' : `${leaseTtlS} s`,
          },
        };
      }
    }
    if (command === 0x07) {
      if (isResp && payloadLen >= 1) {
        const resultCode = dv.getUint8(0);
        const result = RESULT_CODES[resultCode] ?? hex(resultCode);
        return { kind: 'unsubscribe_resp', summary: `Unsubscribe: ${result}`, fields: { result } };
      }
      if (payloadLen >= 2) {
        const targetService = dv.getUint8(0);
        const targetCommand = dv.getUint8(1);
        const svc = serviceName(targetService);
        const cmd = commandName(targetService, targetCommand);
        return {
          kind: 'unsubscribe_req',
          summary: `Unsub ${svc}/${cmd}`,
          fields: { target_service: `${svc} (${hex(targetService)})`, target_command: `${cmd} (${hex(targetCommand)})` },
        };
      }
    }
  }

  // DIAGNOSTIC (0x01) — DTC (0x01): RESPONSE (11 B: [res, 10 B]) or unsolicited EVENT (10 B raw)
  if (service === 0x01 && command === 0x01) {
    if (isResp && payloadLen >= 1) {
      const resCode = dv.getUint8(0);
      const resName = RESULT_CODES[resCode] ?? hex(resCode);
      if (resCode !== 0x00) {
        return {
          kind: 'fault',
          summary: `DTC RESP ERR: ${resName}`,
          fields: { result: resName },
          rawValues: { resultCode: resCode, result: resName },
        };
      }
      if (payloadLen >= 11) {
        const faultId = dv.getUint16(1, true);
        const severityCode = dv.getUint8(3);
        const stateCode = dv.getUint8(4);
        const count = dv.getUint16(5, true);
        const lastTimeMs = dv.getUint32(7, true);
        const sev = FAULT_SEVERITIES[severityCode] ?? hex(severityCode);
        const st = FAULT_STATES[stateCode] ?? hex(stateCode);
        const name = faultName(faultId);
        return {
          kind: 'fault',
          summary: faultId === 0x0000 ? 'DTC END_OF_LIST' : `[${sev}] ${name} (${st}, ×${count})`,
          fields: {
            result: resName,
            dtc_id: `${name} (${hex(faultId, 4)})`,
            severity: sev,
            state: st,
            occurrence_count: `${count}`,
            last_occurrence_ms: `${lastTimeMs} ms`,
          },
          rawValues: { faultId, name, severityCode, severity: sev, stateCode, state: st, count, lastTimeMs },
        };
      }
    } else if (messageClass === 0x2 && payloadLen >= 10) {
      const faultId = dv.getUint16(0, true);
      const severityCode = dv.getUint8(2);
      const stateCode = dv.getUint8(3);
      const count = dv.getUint16(4, true);
      const lastTimeMs = dv.getUint32(6, true);
      const sev = FAULT_SEVERITIES[severityCode] ?? hex(severityCode);
      const st = FAULT_STATES[stateCode] ?? hex(stateCode);
      const name = faultName(faultId);
      return {
        kind: 'fault',
        summary: `[EVENT ${sev}] ${name} (${st}, ×${count})`,
        fields: {
          dtc_id: `${name} (${hex(faultId, 4)})`,
          severity: sev,
          state: st,
          occurrence_count: `${count}`,
          last_occurrence_ms: `${lastTimeMs} ms`,
        },
        rawValues: { faultId, name, severityCode, severity: sev, stateCode, state: st, count, lastTimeMs },
      };
    }
  }

  // DIAGNOSTIC (0x01) — NET_STATS response (0x03, 30 bytes packed)
  if (service === 0x01 && command === 0x03 && isResp && payloadLen >= 30) {
    const resCode = dv.getUint8(0);
    const resName = RESULT_CODES[resCode] ?? hex(resCode);
    const trpId = dv.getUint8(1);
    const trpName = TRANSPORTS[trpId] ?? hex(trpId);
    const rxFrames = dv.getUint32(2, true);
    const txFrames = dv.getUint32(6, true);
    const rxBytes = dv.getUint32(10, true);
    const txBytes = dv.getUint32(14, true);
    const droppedNoRoute = dv.getUint32(18, true);
    const droppedQueueFull = dv.getUint32(22, true);
    const crcErrors = dv.getUint32(26, true);
    return {
      kind: 'net_stats',
      summary: trpId === 0xFF
        ? 'NET_STATS END_OF_LIST'
        : `${trpName}: RX ${rxFrames} (${rxBytes} B) | TX ${txFrames} (${txBytes} B) | Drop(R:${droppedNoRoute} Q:${droppedQueueFull}) CRC:${crcErrors}`,
      fields: {
        result: resName,
        transport: `${trpName} (${hex(trpId)})`,
        rx_frames: `${rxFrames}`,
        tx_frames: `${txFrames}`,
        rx_bytes: `${rxBytes} B`,
        tx_bytes: `${txBytes} B`,
        dropped_no_route: `${droppedNoRoute}`,
        dropped_queue_full: `${droppedQueueFull}`,
        crc_errors: `${crcErrors}`,
      },
      rawValues: { resCode, trpId, trpName, rxFrames, txFrames, rxBytes, txBytes, droppedNoRoute, droppedQueueFull, crcErrors },
    };
  }

  // CALIBRATION (0x02)
  if (service === 0x02 && command === 0x01 && (isStatus || (isResp && respOk)) && bodyLen >= 8) {
    const calState = CAL_STATES[dv.getUint8(bodyOff + 0)] ?? hex(dv.getUint8(bodyOff + 0));
    const routine = CAL_ROUTINES[dv.getUint8(bodyOff + 1)] ?? hex(dv.getUint8(bodyOff + 1));
    const progress = dv.getUint8(bodyOff + 2);
    const stepId = dv.getUint8(bodyOff + 3);
    const lastFaultId = dv.getUint16(bodyOff + 4, true);
    const validMask = dv.getUint16(bodyOff + 6, true);
    return {
      kind: 'cal_status',
      summary: `${calState} | ${routine} (${progress}%)`,
      fields: {
        cal_state: calState,
        active_routine: routine,
        progress: `${progress} %`,
        step_id: `${stepId}`,
        last_fault: lastFaultId ? `${faultName(lastFaultId)} (${hex(lastFaultId, 4)})` : 'NONE',
        valid_mask: hex(validMask, 4),
      },
      rawValues: { calState, routine, progress, stepId, lastFaultId, validMask },
    };
  }

  // PARAMETERS (0x03)
  if (service === 0x03) {
    if (command === 0x01 && !isResp && payloadLen >= 2) {
      const paramId = dv.getUint16(0, true);
      return { kind: 'param_read', summary: `READ param ${hex(paramId, 4)}`, fields: { param_id: hex(paramId, 4) } };
    }
    if (command === 0x01 && isResp && respOk && bodyLen >= 2) {
      const paramId = dv.getUint16(bodyOff, true);
      const valBytes = payload.slice(bodyOff + 2);
      return { kind: 'param_read_resp', summary: `PARAM ${hex(paramId, 4)} = ${bytesToHex(valBytes)}`, fields: { param_id: hex(paramId, 4), value: bytesToHex(valBytes) } };
    }
    if (command === 0x02 && !isResp && payloadLen >= 3) {
      const paramId = dv.getUint16(0, true);
      const valBytes = payload.slice(2);
      return { kind: 'param_write', summary: `WRITE ${hex(paramId, 4)} = ${bytesToHex(valBytes)}`, fields: { param_id: hex(paramId, 4), value: bytesToHex(valBytes) } };
    }
  }

  // MOTION (0x04) — SETPOINT streams
  if (service === 0x04) {
    if (command === 0x01 && payloadLen >= 4) {
      const linearX = dv.getInt16(0, true) * 0.001;
      const angularZ = dv.getInt16(2, true) * 0.001;
      return {
        kind: 'motion_cmd_vel',
        summary: `v=${linearX >= 0 ? '+' : ''}${linearX.toFixed(3)} m/s | ω=${angularZ >= 0 ? '+' : ''}${angularZ.toFixed(3)} rad/s`,
        fields: { linear_x: `${linearX.toFixed(3)} m/s`, angular_z: `${angularZ.toFixed(3)} rad/s` },
        rawValues: { linearX, angularZ },
      };
    }
    if (command === 0x02 && payloadLen >= 4) {
      const linearX = dv.getInt16(0, true) * 0.001;
      const accel = dv.getInt16(2, true) * 0.01;
      return {
        kind: 'motion_linear_vel',
        summary: `v=${linearX >= 0 ? '+' : ''}${linearX.toFixed(3)} m/s | a=${accel.toFixed(2)} m/s²`,
        fields: { linear_x: `${linearX.toFixed(3)} m/s`, target_accel: `${accel.toFixed(2)} m/s²` },
        rawValues: { linearX, accel },
      };
    }
    if (command === 0x03 && payloadLen >= 2) {
      const angularZ = dv.getInt16(0, true) * 0.001;
      return {
        kind: 'motion_angular_vel',
        summary: `ω=${angularZ >= 0 ? '+' : ''}${angularZ.toFixed(3)} rad/s`,
        fields: { angular_z: `${angularZ.toFixed(3)} rad/s` },
        rawValues: { angularZ },
      };
    }
    if (command === 0x04 && payloadLen >= 4) {
      const angle = dv.getInt16(0, true) * 0.01;
      const vel = dv.getUint16(2, true) * 0.01;
      return {
        kind: 'motion_steering_angle',
        summary: `Target ${angle >= 0 ? '+' : ''}${angle.toFixed(2)}° @ ${vel.toFixed(1)}°/s`,
        fields: { target_angle: `${angle.toFixed(2)} deg`, target_angular_velocity: `${vel.toFixed(2)} deg/s` },
        rawValues: { angle, vel },
      };
    }
    if (command === 0x05 && payloadLen >= 4) {
      const demand = dv.getUint16(0, true) * 0.01;
      const decel = dv.getInt16(2, true) * 0.01;
      return {
        kind: 'motion_brake',
        summary: `Demand ${demand.toFixed(1)}% | Decel ${decel.toFixed(2)} m/s²`,
        fields: { target_brake_demand: `${demand.toFixed(2)} %`, target_deceleration: `${decel.toFixed(2)} m/s²` },
        rawValues: { demand, decel },
      };
    }
  }

  // TRACTION (0x05)
  if (service === 0x05) {
    if (command === 0x01 && (isStatus || (isResp && respOk)) && bodyLen >= 10) {
      const speed = dv.getInt16(bodyOff + 0, true) * 0.001;
      const current = dv.getInt16(bodyOff + 2, true) * 0.1;
      const invTemp = dv.getInt16(bodyOff + 4, true) * 0.1;
      const motTemp = dv.getInt16(bodyOff + 6, true) * 0.1;
      const flags = dv.getUint8(bodyOff + 8);
      const torqueLimitPct = dv.getUint8(bodyOff + 9);
      const slip = (flags & 0x01) !== 0 ? 1 : 0;
      return {
        kind: 'traction_status',
        summary: `${speed >= 0 ? '+' : ''}${speed.toFixed(3)} m/s | ${current.toFixed(1)} A | Mot ${motTemp.toFixed(1)}°C | Lim ${torqueLimitPct}%`,
        fields: {
          current_speed: `${speed.toFixed(3)} m/s`,
          motor_current: `${current.toFixed(1)} A`,
          inverter_temp: `${invTemp.toFixed(1)} °C`,
          motor_temp: `${motTemp.toFixed(1)} °C`,
          flags: hex(flags),
          torque_limit_pct: `${torqueLimitPct} %`,
        },
        rawValues: { speed, current, invTemp, motTemp, flags, torqueLimitPct, slip },
      };
    }
    if (command === 0x02 && !isResp && payloadLen >= 2) {
      const limit = dv.getUint16(0, true) * 0.01;
      return { kind: 'traction_torque', summary: `Torque Limit: ${limit.toFixed(2)} %`, fields: { torque_limit: `${limit.toFixed(2)} %` } };
    }
  }

  // STEERING (0x06)
  if (service === 0x06) {
    if (command === 0x01 && (isStatus || (isResp && respOk)) && bodyLen >= 9) {
      const angle = dv.getInt16(bodyOff + 0, true) * 0.01;
      const current = dv.getInt16(bodyOff + 2, true) * 0.1;
      const temp = dv.getInt16(bodyOff + 4, true) * 0.1;
      const yaw = dv.getInt16(bodyOff + 6, true) * 0.01;
      const flags = dv.getUint8(bodyOff + 8);
      const tracking = (flags & 0x01) !== 0;
      return {
        kind: 'steering_status',
        summary: `${angle >= 0 ? '+' : ''}${angle.toFixed(2)}° | ${current.toFixed(1)} A | Yaw ${yaw.toFixed(2)}°/s`,
        fields: {
          current_angle: `${angle.toFixed(2)} deg`,
          motor_current: `${current.toFixed(1)} A`,
          motor_temp: `${temp.toFixed(1)} °C`,
          yaw_rate: `${yaw.toFixed(2)} deg/s`,
          flags: hex(flags),
        },
        rawValues: { angle, current, temp, yaw, flags, tracking },
      };
    }
  }

  // BRAKE (0x07)
  if (service === 0x07) {
    if (command === 0x01 && (isStatus || (isResp && respOk)) && bodyLen >= 9) {
      const pos = dv.getUint16(bodyOff + 0, true) * 0.01;
      const force = dv.getUint16(bodyOff + 2, true);
      const current = dv.getInt16(bodyOff + 4, true) * 0.1;
      const decel = dv.getInt16(bodyOff + 6, true) * 0.01;
      const flags = dv.getUint8(bodyOff + 8);
      const active = (flags & 0x01) !== 0;
      const park = (flags & 0x02) !== 0;
      return {
        kind: 'brake_status',
        summary: `${pos.toFixed(2)} mm | ${force} N | ${park ? 'PARK' : active ? 'ACTIVE' : 'IDLE'}`,
        fields: {
          current_position: `${pos.toFixed(2)} mm`,
          actuator_force: `${force} N`,
          motor_current: `${current.toFixed(1)} A`,
          longitudinal_accel: `${decel.toFixed(2)} m/s²`,
          flags: hex(flags),
        },
        rawValues: { pos, force, current, decel, flags, active, park },
      };
    }
  }

  // BMS (0x08)
  if (service === 0x08 && (isStatus || (isResp && respOk))) {
    if (command === 0x01 && bodyLen >= 16) {
      const packV = dv.getUint16(bodyOff + 0, true) * 0.01;
      const packI = dv.getInt16(bodyOff + 2, true) * 0.1;
      const soc = dv.getUint16(bodyOff + 4, true) * 0.01;
      const temp = dv.getInt16(bodyOff + 6, true) * 0.1;
      const minCell = dv.getUint16(bodyOff + 8, true) * 0.001;
      const maxCell = dv.getUint16(bodyOff + 10, true) * 0.001;
      const nomV = dv.getUint16(bodyOff + 12, true) * 0.01;
      const cells = dv.getUint8(bodyOff + 14);
      const tempSensors = dv.getUint8(bodyOff + 15);
      const deltaMv = Math.round((maxCell - minCell) * 1000);
      return {
        kind: 'bms_status',
        summary: `${packV.toFixed(2)} V | ${packI.toFixed(1)} A | SoC ${soc.toFixed(1)}% | ${temp.toFixed(1)}°C (Δ${deltaMv}mV)`,
        fields: {
          pack_voltage: `${packV.toFixed(2)} V`,
          pack_current: `${packI.toFixed(1)} A`,
          state_of_charge: `${soc.toFixed(2)} %`,
          bms_temperature: `${temp.toFixed(1)} °C`,
          min_cell_voltage: `${minCell.toFixed(3)} V`,
          max_cell_voltage: `${maxCell.toFixed(3)} V`,
          cell_delta: `${deltaMv} mV`,
          nominal_pack_voltage: `${nomV.toFixed(2)} V`,
          cell_count: `${cells}`,
          temp_sensor_count: `${tempSensors}`,
        },
        rawValues: { packV, packI, soc, temp, minCell, maxCell, deltaMv, nomV, cells, tempSensors },
      };
    }
    if (command === 0x02 && bodyLen >= 2) {
      const startIdx = dv.getUint8(bodyOff);
      const count = dv.getUint8(bodyOff + 1);
      const volts = [];
      for (let i = 0; i < count && (bodyOff + 2 + i * 2 + 1) < payloadLen; i++) {
        volts.push(`${(dv.getUint16(bodyOff + 2 + i * 2, true) * 0.001).toFixed(3)}V`);
      }
      return {
        kind: 'bms_cell',
        summary: `Cells #${startIdx}..#${startIdx + count - 1} (${count}): ${volts.slice(0, 4).join(', ')}${volts.length > 4 ? '…' : ''}`,
        fields: { start_index: `${startIdx}`, count: `${count}`, voltages: volts.join(', ') },
      };
    }
    if (command === 0x03 && bodyLen >= 2) {
      const startIdx = dv.getUint8(bodyOff);
      const count = dv.getUint8(bodyOff + 1);
      const temps = [];
      for (let i = 0; i < count && (bodyOff + 2 + i * 2 + 1) < payloadLen; i++) {
        temps.push(`${(dv.getInt16(bodyOff + 2 + i * 2, true) * 0.1).toFixed(1)}°C`);
      }
      return {
        kind: 'bms_temp',
        summary: `Temps #${startIdx}..#${startIdx + count - 1}: ${temps.join(', ')}`,
        fields: { start_index: `${startIdx}`, count: `${count}`, temperatures: temps.join(', ') },
      };
    }
    if (command === 0x04 && bodyLen >= 5) {
      const cellCount = dv.getUint8(bodyOff);
      const mask = dv.getUint32(bodyOff + 1, true);
      return {
        kind: 'bms_balancing',
        summary: `Balancing (${cellCount}S): mask=${hex(mask, 8)}`,
        fields: { cell_count: `${cellCount}`, balancing_mask: hex(mask, 8) },
      };
    }
  }

  // IMU (0x09)
  if (service === 0x09 && (isStatus || (isResp && respOk))) {
    if (command === 0x01 && bodyLen >= 18) {
      const ax = dv.getInt16(bodyOff + 0, true) * 0.01;
      const ay = dv.getInt16(bodyOff + 2, true) * 0.01;
      const az = dv.getInt16(bodyOff + 4, true) * 0.01;
      const gx = dv.getInt16(bodyOff + 6, true) * 0.01;
      const gy = dv.getInt16(bodyOff + 8, true) * 0.01;
      const gz = dv.getInt16(bodyOff + 10, true) * 0.01;
      const mx = dv.getInt16(bodyOff + 12, true) * 0.1;
      const my = dv.getInt16(bodyOff + 14, true) * 0.1;
      const mz = dv.getInt16(bodyOff + 16, true) * 0.1;
      return {
        kind: 'imu_data',
        summary: `A(${ax.toFixed(2)}, ${ay.toFixed(2)}, ${az.toFixed(2)}) m/s² | G(${gx.toFixed(1)}, ${gy.toFixed(1)}, ${gz.toFixed(1)}) °/s`,
        fields: {
          accel_xyz: `${ax.toFixed(2)}, ${ay.toFixed(2)}, ${az.toFixed(2)} m/s²`,
          gyro_xyz: `${gx.toFixed(2)}, ${gy.toFixed(2)}, ${gz.toFixed(2)} deg/s`,
          mag_xyz: `${mx.toFixed(1)}, ${my.toFixed(1)}, ${mz.toFixed(1)} uT`,
        },
        rawValues: { ax, ay, az, gx, gy, gz, mx, my, mz },
      };
    }
    if ((command === 0x02 || command === 0x03 || command === 0x04) && bodyLen >= 6) {
      const scale = command === 0x04 ? 0.1 : 0.01;
      const unit = command === 0x02 ? 'm/s²' : command === 0x03 ? 'deg/s' : 'uT';
      const x = dv.getInt16(bodyOff + 0, true) * scale;
      const y = dv.getInt16(bodyOff + 2, true) * scale;
      const z = dv.getInt16(bodyOff + 4, true) * scale;
      return {
        kind: 'imu_axis',
        summary: `${commandName(service, command)} (${x.toFixed(2)}, ${y.toFixed(2)}, ${z.toFixed(2)}) ${unit}`,
        fields: { x: `${x.toFixed(2)} ${unit}`, y: `${y.toFixed(2)} ${unit}`, z: `${z.toFixed(2)} ${unit}` },
      };
    }
  }

  // LIGHTING (0x0A)
  if (service === 0x0A) {
    if ((command === 0x01 || (command === 0x02 && isResp)) && (isStatus || (isResp && respOk)) && bodyLen >= 6) {
      const head = LIGHT_STATES[dv.getUint8(bodyOff + 0)] ?? hex(dv.getUint8(bodyOff + 0));
      const brake = LIGHT_STATES[dv.getUint8(bodyOff + 1)] ?? hex(dv.getUint8(bodyOff + 1));
      const left = LIGHT_STATES[dv.getUint8(bodyOff + 2)] ?? hex(dv.getUint8(bodyOff + 2));
      const right = LIGHT_STATES[dv.getUint8(bodyOff + 3)] ?? hex(dv.getUint8(bodyOff + 3));
      const hazard = LIGHT_STATES[dv.getUint8(bodyOff + 4)] ?? hex(dv.getUint8(bodyOff + 4));
      const faultFlags = dv.getUint8(bodyOff + 5);
      return {
        kind: 'lighting_status',
        summary: `Head:${head} Brake:${brake} L:${left} R:${right} Haz:${hazard}`,
        fields: { headlight: head, brake_light: brake, turn_left: left, turn_right: right, hazard, fault_flags: hex(faultFlags) },
        rawValues: { head, brake, left, right, hazard, faultFlags },
      };
    }
    if (command === 0x02 && !isResp && payloadLen >= 2) {
      const light = LIGHT_IDS[dv.getUint8(0)] ?? hex(dv.getUint8(0));
      const on = dv.getUint8(1) !== 0;
      return { kind: 'lighting_cmd', summary: `${light} -> ${on ? 'ON' : 'OFF'}`, fields: { light_id: light, state: on ? 'ON' : 'OFF' } };
    }
  }

  if (isResp && payloadLen >= 1) {
    const res = RESULT_CODES[dv.getUint8(0)] ?? hex(dv.getUint8(0));
    return {
      kind: 'generic_resp',
      summary: payloadLen > 1 ? `${res} | ${bytesToHex(payload.slice(1))}` : res,
      fields: { result: res },
    };
  }

  // Fallback raw hex summary
  return {
    kind: 'raw',
    summary: payloadLen > 0 ? bytesToHex(payload) : '(empty payload)',
    fields: {},
  };
}

/**
 * Byte-by-byte UART framing state machine matching DEOS Linker / LoRa L2 & diagnosis nodes:
 *
 * Frame: [0xAA][0x55][Flag: 1B][Length: 1B][Payload: Length B][crc_lo][crc_hi]
 * where Length <= BRIDGE_MAX_PAYLOAD_LEN (100)
 * and crc = crc16_itu_t(0xFFFF, [Flag, Length, Payload], 2 + Length) (little-endian).
 */
export class UartFrameParser {
  constructor({ onFrame, onAck, onCrcError, crcMode = 'ccitt-false' }) {
    this.onFrame = onFrame;
    this.onAck = onAck;
    this.onCrcError = onCrcError;
    this.crcMode = crcMode;
    this.reset();
  }

  reset() {
    this.state = 0;
    this.flag = 0;
    this.expectedLen = 0;
    this.rxBuf = [];
    this.crcLo = 0;
  }

  feed(chunk) {
    for (let i = 0; i < chunk.length; i++) {
      const b = chunk[i] & 0xFF;

      switch (this.state) {
        case 0: // Wait MAGIC 1 (0xAA)
          if (b === UART_MAGIC_1) this.state = 1;
          break;
        case 1: // Wait MAGIC 2 (0x55)
          if (b === UART_MAGIC_2) {
            this.state = 2;
          } else if (b !== UART_MAGIC_1) {
            this.state = 0;
          }
          break;
        case 2: // Flag (1 byte)
          this.flag = b;
          this.state = 3;
          break;
        case 3: // Length (1 byte)
          this.expectedLen = b;
          this.rxBuf = [];
          if (b > BRIDGE_MAX_PAYLOAD_LEN) {
            // Invalid length — resync immediately (check if current byte starts a new magic)
            this.state = b === UART_MAGIC_1 ? 1 : 0;
          } else if (b === 0) {
            this.state = 5;
          } else {
            this.state = 4;
          }
          break;
        case 4: // Payload bytes (Length bytes)
          this.rxBuf.push(b);
          if (this.rxBuf.length >= this.expectedLen) {
            this.state = 5;
          }
          break;
        case 5: // CRC low byte
          this.crcLo = b;
          this.state = 6;
          break;
        case 6: { // CRC high byte
          const rxCrc = this.crcLo | (b << 8);
          const payloadBytes = new Uint8Array(this.rxBuf);
          const body = new Uint8Array(2 + payloadBytes.length);
          body[0] = this.flag;
          body[1] = this.expectedLen;
          body.set(payloadBytes, 2);

          const calcFalse = crc16CcittFalse(0xFFFF, body);
          const calcZephyr = crc16ZephyrCcitt(0xFFFF, body);

          let matchedVariant = null;
          if (this.crcMode === 'ccitt-false' && calcFalse === rxCrc) matchedVariant = 'ccitt-false';
          else if (this.crcMode === 'zephyr' && calcZephyr === rxCrc) matchedVariant = 'zephyr';
          else if (this.crcMode === 'auto') {
            if (calcFalse === rxCrc) matchedVariant = 'ccitt-false';
            else if (calcZephyr === rxCrc) matchedVariant = 'zephyr';
          }

          const wireBytes = new Uint8Array(2 + body.length + 2);
          wireBytes[0] = UART_MAGIC_1;
          wireBytes[1] = UART_MAGIC_2;
          wireBytes.set(body, 2);
          wireBytes[2 + body.length] = this.crcLo;
          wireBytes[2 + body.length + 1] = b;

          if (matchedVariant) {
            if (this.flag === BRIDGE_FLAG_IS_ACK) {
              this.onAck?.({
                ackedCrc: payloadBytes.length >= 2 ? (payloadBytes[0] | (payloadBytes[1] << 8)) : null,
                wireBytes,
                crc: rxCrc,
                crcVariant: matchedVariant,
              });
            } else {
              this.onFrame?.({
                flag: this.flag,
                length: this.expectedLen,
                payloadBytes,
                wireBytes,
                crc: rxCrc,
                crcVariant: matchedVariant,
              });
            }
          } else {
            this.onCrcError?.({
              rxCrc,
              calcZephyr,
              calcFalse,
              wireBytes,
            });
          }

          this.state = 0;
          break;
        }
      }
    }
  }
}
