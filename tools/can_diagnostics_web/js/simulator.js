/**
 * Realistic DEOS CAN-FD Vehicle Bus Simulator.
 *
 * Generates real CRC-16 framed UART byte chunks matching
 * apps/diagnosis_control_node/src/main.c so the web app can be tested
 * end-to-end without hardware attached.
 */

import {
  DEOS_PROTOCOL_VERSION,
  OTA_STATUS_FLAG_CONFIRMED,
  OTA_STATUS_FLAG_ENABLED,
  OTA_STATUS_FLAG_UPGRADE_PENDING,
  crc16CcittFalse,
  encodeUniversalFrame,
  wrapUartFrame,
} from './deos_protocol.js?v=3';

export class DeosBusSimulator {
  constructor(onBytes) {
    this.onBytes = onBytes;
    this.timer = null;
    this.tick = 0;
    this.seq = 0;
    this.startTime = Date.now();
    this.ota = {
      mode: 0,
      state: 0,
      err: 0,
      confirmed: true,
      pending: false,
      written: 0,
      expected: 0,
      owner: 0,
      ver: [2, 0, 0],
      pendingVer: [2, 0, 0],
    };
  }

  handleOutgoing({ destination, source, service, command, messageClass, payload }) {
    const reply = (res, extra = new Uint8Array(0)) => {
      const out = new Uint8Array(1 + extra.length);
      out[0] = res;
      out.set(extra, 1);
      setTimeout(() => {
        if (!this.running) return;
        this.#emit({
          priority: 4,
          messageClass: 0x5,
          service,
          source: destination,
          destination: source,
          command,
          payload: out,
        });
      }, 4);
    };

    if (service === 0x00 && command === 0x02 && messageClass === 0x1) {
      this.ota.mode = payload[0] ?? 0;
      reply(0, new Uint8Array([this.ota.mode]));
      return true;
    }
    if (service !== 0x0B) return false;

    if (command === 0x01 && messageClass === 0x4) {
      const buf = new ArrayBuffer(16);
      const dv = new DataView(buf);
      let flags = OTA_STATUS_FLAG_ENABLED;
      if (this.ota.confirmed) flags |= OTA_STATUS_FLAG_CONFIRMED;
      if (this.ota.pending) flags |= OTA_STATUS_FLAG_UPGRADE_PENDING;
      dv.setUint8(0, this.ota.state);
      dv.setUint8(1, this.ota.err);
      dv.setUint8(2, flags);
      dv.setUint8(3, 0x01); // STM32H5
      dv.setUint32(4, this.ota.written, true);
      dv.setUint32(8, this.ota.expected, true);
      dv.setUint8(12, this.ota.ver[0]);
      dv.setUint8(13, this.ota.ver[1]);
      dv.setUint8(14, this.ota.ver[2]);
      dv.setUint8(15, this.ota.owner);
      reply(0, new Uint8Array(buf));
      return true;
    }
    if (command === 0x02 && messageClass === 0x1) {
      if (this.ota.mode !== 2) { reply(4); return true; }
      const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      this.ota.expected = dv.getUint32(0, true);
      this.ota.pendingVer = [dv.getUint8(6), dv.getUint8(7), dv.getUint8(8)];
      this.ota.written = 0;
      this.ota.state = 2; // RECEIVING
      this.ota.err = 0;
      this.ota.owner = source;
      this.ota.pending = false;
      const resp = new ArrayBuffer(11);
      const rdv = new DataView(resp);
      rdv.setUint16(0, 52, true);
      rdv.setUint8(2, 1);
      rdv.setUint32(3, 0, true);
      rdv.setUint32(7, 983040, true);
      reply(0, new Uint8Array(resp));
      return true;
    }
    if (command === 0x03 && messageClass === 0x1) {
      const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      const off = dv.getUint32(0, true);
      const rxCrc = dv.getUint16(4, true);
      const data = payload.subarray(6);
      const body = new Uint8Array(4 + data.length);
      body.set(payload.subarray(0, 4), 0);
      body.set(data, 4);
      const calc = crc16CcittFalse(0xFFFF, body);
      const out = new ArrayBuffer(4);
      if (calc !== rxCrc) {
        new DataView(out).setUint32(0, this.ota.written, true);
        reply(2, new Uint8Array(out));
        return true;
      }
      if (off === this.ota.written) {
        this.ota.written += data.length;
      }
      new DataView(out).setUint32(0, this.ota.written, true);
      reply(0, new Uint8Array(out));
      return true;
    }
    if (command === 0x04 && messageClass === 0x1) {
      this.ota.state = 4; // READY_TO_REBOOT
      this.ota.pending = true;
      const out = new ArrayBuffer(4);
      new DataView(out).setUint32(0, this.ota.written, true);
      reply(0, new Uint8Array(out));
      return true;
    }
    if (command === 0x05 && messageClass === 0x1) {
      this.ota.state = 0;
      this.ota.confirmed = false;
      this.ota.pending = false;
      this.ota.ver = [...this.ota.pendingVer];
      this.ota.owner = 0;
      reply(0);
      return true;
    }
    if (command === 0x06 && messageClass === 0x1) {
      this.ota.confirmed = true;
      reply(0, new Uint8Array([1]));
      return true;
    }
    if (command === 0x07 && messageClass === 0x1) {
      this.ota.state = 0;
      this.ota.err = 10;
      this.ota.written = 0;
      this.ota.expected = 0;
      this.ota.owner = 0;
      this.ota.pending = false;
      reply(0);
      return true;
    }
    return false;
  }

  start() {
    if (this.timer) return;
    this.startTime = Date.now();
    this.tick = 0;
    this.timer = setInterval(() => this.#step(), 120);
  }

  stop() {
    if (!this.timer) return;
    clearInterval(this.timer);
    this.timer = null;
  }

  get running() {
    return this.timer !== null;
  }

  #nextSeq() {
    this.seq = (this.seq + 1) & 0xFF;
    return this.seq;
  }

  #emit(msg) {
    const uf = encodeUniversalFrame({
      version: DEOS_PROTOCOL_VERSION,
      sequence: this.#nextSeq(),
      ...msg,
    });
    const wire = wrapUartFrame(uf, 'ccitt-false');
    this.onBytes(wire);
  }

  #step() {
    this.tick++;
    const t = (Date.now() - this.startTime) * 0.001;

    // 1. Traction Status (~every 240ms)
    if (this.tick % 2 === 0) {
      const speed = Math.max(0, 6.2 + Math.sin(t * 0.6) * 4.1);
      const current = 18.5 + Math.sin(t * 0.6) * 14.0 + Math.random() * 1.2;
      const invTemp = 41.2 + Math.sin(t * 0.1) * 1.8;
      const motTemp = 54.6 + Math.sin(t * 0.08) * 2.5;

      const buf = new ArrayBuffer(10);
      const dv = new DataView(buf);
      dv.setInt16(0, Math.round(speed * 1000), true);
      dv.setInt16(2, Math.round(current * 10), true);
      dv.setInt16(4, Math.round(invTemp * 10), true);
      dv.setInt16(6, Math.round(motTemp * 10), true);
      dv.setUint8(8, 0x00); // flags: OK
      dv.setUint8(9, 100);  // torque_limit_pct: 100%

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x05, // TRACTION
        source: 0x10, // TRACTION
        destination: 0x01, // MAIN_STM32
        command: 0x01, // STATUS
        payload: new Uint8Array(buf),
      });
    }

    // 2. Steering Status (~every 240ms, offset)
    if (this.tick % 2 === 1) {
      const angle = Math.sin(t * 0.85) * 22.5;
      const yaw = Math.cos(t * 0.85) * 14.2;
      const current = 2.4 + Math.abs(Math.cos(t * 0.85)) * 6.5;
      const temp = 37.8 + Math.sin(t * 0.05) * 0.9;

      const buf = new ArrayBuffer(9);
      const dv = new DataView(buf);
      dv.setInt16(0, Math.round(angle * 100), true);
      dv.setInt16(2, Math.round(current * 10), true);
      dv.setInt16(4, Math.round(temp * 10), true);
      dv.setInt16(6, Math.round(yaw * 100), true);
      dv.setUint8(8, 0x03); // TRACKING | HOMED

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x06, // STEERING
        source: 0x11, // STEERING
        destination: 0x01, // MAIN_STM32
        command: 0x01, // STATUS
        payload: new Uint8Array(buf),
      });
    }

    // 3. IMU Data (~every 360ms)
    if (this.tick % 3 === 0) {
      const buf = new ArrayBuffer(18);
      const dv = new DataView(buf);
      dv.setInt16(0, Math.round((Math.cos(t * 0.6) * 1.4) * 100), true);
      dv.setInt16(2, Math.round((Math.sin(t * 0.85) * 0.9) * 100), true);
      dv.setInt16(4, Math.round((9.81 + (Math.random() - 0.5) * 0.08) * 100), true);
      dv.setInt16(6, Math.round(((Math.random() - 0.5) * 0.6) * 100), true);
      dv.setInt16(8, Math.round(((Math.random() - 0.5) * 0.5) * 100), true);
      dv.setInt16(10, Math.round((Math.cos(t * 0.85) * 14.2) * 100), true);
      dv.setInt16(12, 230, true);
      dv.setInt16(14, -140, true);
      dv.setInt16(16, 420, true);

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x09, // IMU
        source: 0x13, // IMU
        destination: 0x01, // MAIN_STM32
        command: 0x01, // ALL_DATA
        payload: new Uint8Array(buf),
      });
    }

    // 4. Brake Status (~every 480ms)
    if (this.tick % 4 === 0) {
      const braking = Math.sin(t * 0.6) < -0.3;
      const pos = braking ? 12.4 + Math.random() * 2.5 : 0.4;
      const force = braking ? Math.round(420 + Math.random() * 90) : 0;
      const current = braking ? 9.4 : 0.3;
      const decel = braking ? -2.4 : 0.0;

      const buf = new ArrayBuffer(9);
      const dv = new DataView(buf);
      dv.setUint16(0, Math.round(pos * 100), true);
      dv.setUint16(2, force, true);
      dv.setInt16(4, Math.round(current * 10), true);
      dv.setInt16(6, Math.round(decel * 100), true);
      dv.setUint8(8, braking ? 0x01 : 0x00); // flags: ACTIVE

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x07, // BRAKE
        source: 0x12, // BRAKE
        destination: 0x01, // MAIN_STM32
        command: 0x01, // STATUS
        payload: new Uint8Array(buf),
      });
    }

    // 5. BMS Main Status (~every 600ms)
    if (this.tick % 5 === 0) {
      const soc = Math.max(15, 84.5 - t * 0.02);
      const packV = 52.4 + (soc - 80) * 0.08 + (Math.random() - 0.5) * 0.06;
      const packI = -(16.2 + Math.sin(t * 0.6) * 11.5);
      const minCell = 3.695 + (Math.random() - 0.5) * 0.004;
      const maxCell = 3.718 + (Math.random() - 0.5) * 0.004;

      const buf = new ArrayBuffer(16);
      const dv = new DataView(buf);
      dv.setUint16(0, Math.round(packV * 100), true);
      dv.setInt16(2, Math.round(packI * 10), true);
      dv.setUint16(4, Math.round(soc * 100), true);
      dv.setInt16(6, Math.round((31.4 + Math.sin(t * 0.1) * 0.6) * 10), true);
      dv.setUint16(8, Math.round(minCell * 1000), true);
      dv.setUint16(10, Math.round(maxCell * 1000), true);
      dv.setUint16(12, 5180, true); // 51.80 V nominal
      dv.setUint8(14, 20);
      dv.setUint8(15, 4);

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x08, // BMS
        source: 0x20, // BMS_MAIN
        destination: 0x01, // MAIN_STM32
        command: 0x01, // STATUS
        payload: new Uint8Array(buf),
      });
    }

    // 6. Lighting Status (~every 840ms)
    if (this.tick % 7 === 0) {
      const braking = Math.sin(t * 0.6) < -0.3;
      const turningRight = Math.sin(t * 0.85) > 0.6;
      const buf = new Uint8Array([
        0x01, // HEADLIGHT ON
        braking ? 0x01 : 0x00,
        0x00,
        turningRight ? 0x02 : 0x00, // BLINKING
        0x00,
        0x00,
      ]);

      this.#emit({
        priority: 3,
        messageClass: 0x3, // STATUS
        service: 0x0A, // LIGHTING
        source: 0x01, // MAIN_STM32
        destination: 0xFE, // CAN_BROADCAST
        command: 0x01, // STATUS
        payload: buf,
      });
    }

    // 7. Heartbeats (~every 960ms)
    if (this.tick % 8 === 0) {
      const nodes = [
        [0x01, 0x03], // MAIN_STM32 -> ACTIVE
        [0x10, 0x03], // TRACTION -> ACTIVE
        [0x11, 0x03], // STEERING -> ACTIVE
        [0x12, 0x03], // BRAKE -> ACTIVE
        [0x22, 0x02], // BMS_GATEWAY -> READY
      ];
      const [src, state] = nodes[Math.floor(this.tick / 8) % nodes.length];
      this.#emit({
        priority: 5,
        messageClass: 0x3, // STATUS
        service: 0x00, // SYSTEM
        source: src,
        destination: 0xFE, // CAN_BROADCAST
        command: 0x04, // HEARTBEAT
        payload: new Uint8Array([state]),
      });
    }

    // 8. Calibration Status (~every 2.4s)
    if (this.tick % 20 === 0) {
      const buf = new ArrayBuffer(8);
      const dv = new DataView(buf);
      dv.setUint8(0, 0x04); // SAVED
      dv.setUint8(1, 0x40); // IMU_STATIC_BIAS
      dv.setUint8(2, 100);
      dv.setUint8(3, 3);
      dv.setUint16(4, 0x0000, true);
      dv.setUint16(6, 0x0003, true);

      this.#emit({
        priority: 4,
        messageClass: 0x3, // STATUS
        service: 0x02, // CALIBRATION
        source: 0x01, // MAIN_STM32
        destination: 0x02,
        command: 0x01, // STATUS
        payload: new Uint8Array(buf),
      });
    }

    // 9. Occasional Diagnostic Fault Event (~every 6s)
    if (this.tick % 50 === 12) {
      const faults = [
        { src: 0x20, id: 0x0406, sev: 0x02, state: 0x01 }, // BMS_CELL_IMBALANCE WARNING
        { src: 0x10, id: 0x0043, sev: 0x03, state: 0x02 }, // CAN_RX_QUEUE_FULL ERROR LATCHED
      ];
      const f = faults[Math.floor(this.tick / 50) % faults.length];
      const buf = new ArrayBuffer(10);
      const dv = new DataView(buf);
      dv.setUint16(0, f.id, true);
      dv.setUint8(2, f.sev);
      dv.setUint8(3, f.state);
      dv.setUint16(4, Math.floor(this.tick / 50) + 1, true);
      dv.setUint32(6, Math.round(t * 1000), true);

      this.#emit({
        priority: 0,
        messageClass: 0x2, // EVENT
        service: 0x01, // DIAGNOSTIC
        source: f.src,
        destination: 0x02, // GROUND_CONTROL
        command: 0x01, // DTC (DEOS_CLASS_EVENT)
        payload: new Uint8Array(buf),
      });
    }
  }
}
