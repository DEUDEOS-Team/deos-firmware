/**
 * DEOS Core OTA Bootloader Engine (DEOS_SERVICE_OTA = 0x0B)
 *
 * Pure-JS firmware parser (.bin / Intel .hex / ELF32 LE), MCUboot header
 * inspector, Web Crypto SHA-256 digester, and step-by-step / automated chunk
 * streamer with CRC-16/CCITT-FALSE, retries, offset resync, and NO session timeout.
 */

import {
  OTA_BEGIN_FLAG_PERMANENT,
  OTA_ERRORS,
  OTA_MAX_CHUNK_DATA,
  OTA_STATES,
  OTA_STATUS_FLAG_CONFIRMED,
  OTA_STATUS_FLAG_ENABLED,
  OTA_STATUS_FLAG_UPGRADE_PENDING,
  crc16CcittFalse,
} from './deos_protocol.js?v=3';

export const MCUBOOT_MAGIC = 0x96F3B83D;

export function parseIntelHex(text) {
  let upper = 0;
  const chunks = [];
  let minAddr = null;
  let maxEnd = 0;

  const lines = text.split(/\r?\n/);
  for (let idx = 0; idx < lines.length; idx++) {
    const line = lines[idx].trim();
    if (!line) continue;
    if (!line.startsWith(':')) {
      throw new Error(`Invalid Intel HEX line ${idx + 1}: missing ':'`);
    }
    const hex = line.slice(1);
    if (hex.length < 10 || hex.length % 2 !== 0) {
      throw new Error(`Invalid Intel HEX line ${idx + 1}: bad length`);
    }
    const rec = new Uint8Array(hex.length / 2);
    let sum = 0;
    for (let i = 0; i < rec.length; i++) {
      const b = parseInt(hex.slice(i * 2, i * 2 + 2), 16);
      if (Number.isNaN(b)) throw new Error(`Invalid hex byte on line ${idx + 1}`);
      rec[i] = b;
      sum = (sum + b) & 0xFF;
    }
    if (sum !== 0) {
      throw new Error(`Intel HEX checksum failed on line ${idx + 1}`);
    }

    const len = rec[0];
    const addr = (rec[1] << 8) | rec[2];
    const type = rec[3];
    const data = rec.slice(4, 4 + len);

    if (type === 0x00) {
      const fullAddr = (upper + addr) >>> 0;
      chunks.push({ addr: fullAddr, data });
      if (minAddr === null || fullAddr < minAddr) minAddr = fullAddr;
      if (fullAddr + len > maxEnd) maxEnd = fullAddr + len;
    } else if (type === 0x01) {
      break;
    } else if (type === 0x02) {
      upper = ((data[0] << 8) | data[1]) << 4;
    } else if (type === 0x04) {
      upper = (((data[0] << 8) | data[1]) << 16) >>> 0;
    }
  }

  if (minAddr === null) {
    throw new Error('Intel HEX contains no data records');
  }

  const out = new Uint8Array(maxEnd - minAddr);
  out.fill(0xFF);
  for (const ch of chunks) {
    out.set(ch.data, ch.addr - minAddr);
  }
  return out;
}

export function parseElf32(arrayBuffer) {
  const bytes = new Uint8Array(arrayBuffer);
  if (bytes.length < 52 ||
      bytes[0] !== 0x7F || bytes[1] !== 0x45 || bytes[2] !== 0x4C || bytes[3] !== 0x46) {
    throw new Error('Not a valid ELF binary');
  }
  if (bytes[4] !== 1 || bytes[5] !== 1) {
    throw new Error('Only ELF32 little-endian firmware files are supported');
  }

  const dv = new DataView(arrayBuffer);
  const ePhoff = dv.getUint32(28, true);
  const ePhentsize = dv.getUint16(42, true);
  const ePhnum = dv.getUint16(44, true);

  const segs = [];
  let minAddr = null;
  let maxEnd = 0;

  for (let i = 0; i < ePhnum; i++) {
    const off = ePhoff + i * ePhentsize;
    if (off + 32 > bytes.length) break;
    const pType = dv.getUint32(off, true);
    const pOffset = dv.getUint32(off + 4, true);
    const pVaddr = dv.getUint32(off + 8, true);
    const pPaddr = dv.getUint32(off + 12, true);
    const pFilesz = dv.getUint32(off + 16, true);
    if (pType !== 1 || pFilesz === 0) continue; // PT_LOAD
    const loadAddr = pPaddr !== 0 ? pPaddr : pVaddr;
    segs.push({ addr: loadAddr, data: bytes.slice(pOffset, pOffset + pFilesz) });
    if (minAddr === null || loadAddr < minAddr) minAddr = loadAddr;
    if (loadAddr + pFilesz > maxEnd) maxEnd = loadAddr + pFilesz;
  }

  if (minAddr === null) {
    throw new Error('ELF contains no PT_LOAD segments');
  }

  const out = new Uint8Array(maxEnd - minAddr);
  out.fill(0xFF);
  for (const s of segs) {
    out.set(s.data, s.addr - minAddr);
  }
  return out;
}

export async function parseFirmwareFile(filename, arrayBuffer) {
  const lower = filename.toLowerCase();
  if (lower.endsWith('.hex')) {
    const text = new TextDecoder().decode(arrayBuffer);
    return { bytes: parseIntelHex(text), format: 'HEX->BIN' };
  }
  if (lower.endsWith('.elf')) {
    return { bytes: parseElf32(arrayBuffer), format: 'ELF->BIN' };
  }
  return { bytes: new Uint8Array(arrayBuffer), format: 'BIN' };
}

export function inspectMcubootHeader(bytes) {
  if (bytes.length < 32) {
    return { valid: false, version: [0, 0, 0], declaredSize: 0 };
  }
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const magic = dv.getUint32(0, true);
  const hdrSize = dv.getUint16(8, true);
  const imgSize = dv.getUint32(12, true);
  const maj = dv.getUint8(20);
  const min = dv.getUint8(21);
  const rev = dv.getUint16(22, true);
  return {
    valid: magic === MCUBOOT_MAGIC,
    version: [maj, min, rev],
    declaredSize: hdrSize + imgSize,
  };
}

export async function computeSha256(bytes) {
  const digest = await crypto.subtle.digest('SHA-256', bytes);
  return new Uint8Array(digest);
}

export function bytesToHexCompact(bytes) {
  return Array.from(bytes, (b) => b.toString(16).padStart(2, '0')).join('');
}

export function decodeOtaStatus(payload) {
  if (!payload || payload.length < 17) return null;
  const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const resultCode = dv.getUint8(0);
  const stateCode = dv.getUint8(1);
  const errCode = dv.getUint8(2);
  const flags = dv.getUint8(3);
  return {
    resultCode,
    stateCode,
    stateName: OTA_STATES[stateCode] ?? `STATE_${stateCode}`,
    errCode,
    errName: OTA_ERRORS[errCode] ?? `ERR_${errCode}`,
    confirmed: (flags & OTA_STATUS_FLAG_CONFIRMED) !== 0,
    upgradePending: (flags & OTA_STATUS_FLAG_UPGRADE_PENDING) !== 0,
    enabled: (flags & OTA_STATUS_FLAG_ENABLED) !== 0,
    hwType: dv.getUint8(4),
    bytesWritten: dv.getUint32(5, true),
    expectedSize: dv.getUint32(9, true),
    version: `${dv.getUint8(13)}.${dv.getUint8(14)}.${dv.getUint8(15)}`,
    sessionSrc: dv.getUint8(16),
  };
}

export class DeosOtaEngine {
  constructor({ sendFrame, onLog, onProgress, onState }) {
    this.sendFrame = sendFrame;
    this.onLog = onLog;
    this.onProgress = onProgress;
    this.onState = onState;

    this.firmware = null;
    this.sha256 = null;
    this.header = null;
    this.maxChunk = OTA_MAX_CHUNK_DATA;
    this.offset = 0;
    this.streaming = false;
    this.paused = false;
    this.pending = null;
  }

  setFirmware({ bytes, header, sha256, filename, format }) {
    this.firmware = bytes;
    this.header = header;
    this.sha256 = sha256;
    this.offset = 0;
    this.onProgress?.(0, bytes.length, 0);
    this.onLog?.(
      `Loaded ${filename} (${format}, ${bytes.length} B, MCUboot=${header.valid ? 'OK' : 'NO'}, ver=${header.version.join('.')})`,
    );
  }

  handleResponse(msg) {
    if (!this.pending) return false;
    const p = this.pending;
    if (msg.messageClass === 0x5 &&
        msg.service === p.service &&
        msg.command === p.command &&
        msg.source === p.dst) {
      clearTimeout(p.timer);
      this.pending = null;
      p.resolve(msg.payload);
      return true;
    }
    return false;
  }

  async #request({ dst, source, service, command, messageClass = 0x1, payload = new Uint8Array(0), timeoutMs = 2000 }) {
    if (this.pending) {
      throw new Error('Another OTA request is already waiting for a response');
    }
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        if (this.pending && this.pending.timer === timer) {
          this.pending = null;
          reject(new Error(`Timeout waiting for RESPONSE (svc=0x${service.toString(16)}, cmd=0x${command.toString(16)})`));
        }
      }, timeoutMs);

      this.pending = { dst, service, command, timer, resolve, reject };
      this.sendFrame({
        destination: dst,
        source,
        service,
        command,
        messageClass,
        priority: 4,
        payload,
        ack: true,
      }).catch((err) => {
        clearTimeout(timer);
        if (this.pending && this.pending.timer === timer) {
          this.pending = null;
        }
        reject(err);
      });
    });
  }

  async setMode({ source, mode }) {
    const resp = await this.#request({
      dst: 0x01,
      source,
      service: 0x00,
      command: 0x02,
      messageClass: 0x1,
      payload: new Uint8Array([mode]),
    });
    const res = resp[0];
    this.onLog?.(`SYSTEM/MODE(${mode === 2 ? 'SERVICE' : 'MANUAL'}) -> result=${res}`);
    return res;
  }

  async queryStatus({ target, source }) {
    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x01,
      messageClass: 0x4,
      payload: new Uint8Array(0),
    });
    const st = decodeOtaStatus(resp);
    if (st) {
      this.onState?.(st);
      this.onLog?.(
        `OTA_STATUS: state=${st.stateName} err=${st.errName} ver=${st.version} confirmed=${st.confirmed} written=${st.bytesWritten}/${st.expectedSize}`,
      );
    }
    return st;
  }

  async begin({ target, source, hwType, permanent = false }) {
    if (!this.firmware) throw new Error('Load a firmware file first');
    const buf = new ArrayBuffer(12);
    const dv = new DataView(buf);
    dv.setUint32(0, this.firmware.length, true);
    dv.setUint8(4, target);
    dv.setUint8(5, hwType);
    dv.setUint8(6, this.header.version[0]);
    dv.setUint8(7, this.header.version[1]);
    dv.setUint8(8, this.header.version[2]);
    dv.setUint8(9, permanent ? OTA_BEGIN_FLAG_PERMANENT : 0);
    dv.setUint16(10, 0, true);

    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x02,
      messageClass: 0x1,
      payload: new Uint8Array(buf),
      timeoutMs: 5000,
    });
    const res = resp[0];
    if (res === 0 && resp.length >= 12) {
      const rdv = new DataView(resp.buffer, resp.byteOffset, resp.byteLength);
      this.maxChunk = rdv.getUint16(1, true) || OTA_MAX_CHUNK_DATA;
      this.offset = rdv.getUint32(4, true);
      const slotCap = rdv.getUint32(8, true);
      this.onLog?.(`OTA_BEGIN OK (chunk=${this.maxChunk} B, slot1=${slotCap} B, resume=${this.offset})`);
      this.onProgress?.(this.offset, this.firmware.length, 0);
    } else {
      this.onLog?.(`OTA_BEGIN FAILED (result=${res})`);
    }
    return res;
  }

  pauseStream() {
    this.paused = true;
    this.onLog?.(`Stream paused at offset ${this.offset} B (target has no session timeout).`);
  }

  async stream({ target, source }) {
    if (!this.firmware) throw new Error('Load a firmware file first');
    if (this.streaming) return;
    this.streaming = true;
    this.paused = false;

    const total = this.firmware.length;
    const t0 = performance.now();
    const startOff = this.offset;

    try {
      while (this.offset < total && !this.paused) {
        const chunkLen = Math.min(this.maxChunk, total - this.offset);
        const chunk = this.firmware.slice(this.offset, this.offset + chunkLen);

        const body = new Uint8Array(4 + chunkLen);
        new DataView(body.buffer).setUint32(0, this.offset, true);
        body.set(chunk, 4);
        const crc = crc16CcittFalse(0xFFFF, body);

        const pl = new Uint8Array(6 + chunkLen);
        pl.set(body.subarray(0, 4), 0);
        new DataView(pl.buffer).setUint16(4, crc, true);
        pl.set(chunk, 6);

        let sent = false;
        for (let attempt = 0; attempt < 5; attempt++) {
          try {
            const resp = await this.#request({
              dst: target,
              source,
              service: 0x0B,
              command: 0x03,
              messageClass: 0x1,
              payload: pl,
              timeoutMs: 2500,
            });
            const res = resp[0];
            const nextOff = resp.length >= 5
              ? new DataView(resp.buffer, resp.byteOffset, resp.byteLength).getUint32(1, true)
              : this.offset;
            if (res === 0) {
              this.offset = nextOff;
              sent = true;
              break;
            }
            if (res === 3) { // OUT_OF_RANGE resync
              this.offset = nextOff;
              sent = true;
              break;
            }
            this.onLog?.(`OTA_DATA retry ${attempt + 1}/5 at off=${this.offset} (res=${res})`);
          } catch (err) {
            this.onLog?.(`OTA_DATA retry ${attempt + 1}/5 at off=${this.offset} (${err.message})`);
          }
        }
        if (!sent) {
          throw new Error(`OTA_DATA failed after 5 retries at offset ${this.offset}`);
        }

        const elapsedS = Math.max(0.001, (performance.now() - t0) * 0.001);
        const kbps = ((this.offset - startOff) / 1024) / elapsedS;
        this.onProgress?.(this.offset, total, kbps);
      }
      if (this.offset >= total) {
        this.onLog?.(`Stream complete (${total}/${total} B). Ready for OTA_FINISH.`);
      }
    } finally {
      this.streaming = false;
    }
  }

  async finish({ target, source }) {
    if (!this.sha256) throw new Error('Load a firmware file first');
    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x04,
      messageClass: 0x1,
      payload: this.sha256,
      timeoutMs: 10000,
    });
    const res = resp[0];
    this.onLog?.(res === 0 ? 'OTA_FINISH OK (SHA-256 + MCUboot header verified in slot1!)' : `OTA_FINISH FAILED (result=${res})`);
    return res;
  }

  async reboot({ target, source, delayMs = 300 }) {
    const buf = new ArrayBuffer(2);
    new DataView(buf).setUint16(0, delayMs, true);
    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x05,
      messageClass: 0x1,
      payload: new Uint8Array(buf),
    });
    this.onLog?.(`OTA_REBOOT(${delayMs} ms) -> result=${resp[0]}`);
    return resp[0];
  }

  async confirm({ target, source }) {
    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x06,
      messageClass: 0x1,
      payload: new Uint8Array(0),
    });
    const confirmed = resp.length >= 2 ? resp[1] === 1 : false;
    this.onLog?.(`OTA_CONFIRM -> result=${resp[0]}, confirmed=${confirmed}`);
    return { res: resp[0], confirmed };
  }

  async abort({ target, source }) {
    this.paused = true;
    const resp = await this.#request({
      dst: target,
      source,
      service: 0x0B,
      command: 0x07,
      messageClass: 0x1,
      payload: new Uint8Array(0),
    });
    this.offset = 0;
    this.onLog?.(`OTA_ABORT -> result=${resp[0]}`);
    return resp[0];
  }
}
