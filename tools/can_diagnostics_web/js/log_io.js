/**
 * DEOS Log I/O:
 *  - Converts CSV captures into canonical JSONL first (csvToJsonl)
 *  - Parses STM32 SD card JSONL (/SD:/deos_log.jsonl) and converted CSV JSONL
 *  - Serializes live/imported packets to canonical JSONL
 */

import {
  CLASSES,
  COMMANDS,
  DEOS_MAX_PAYLOAD_LEN,
  DEOS_PROTOCOL_VERSION,
  NODES,
  PARAM_COMMANDS,
  PRIORITIES,
  SERVICES,
  bytesToHex,
  encodeUniversalFrame,
  wrapUartFrame,
} from './deos_protocol.js?v=3';

function invertMap(obj) {
  const out = new Map();
  for (const [k, v] of Object.entries(obj)) {
    const label = typeof v === 'string' ? v : v.name;
    out.set(label.toUpperCase(), Number(k));
  }
  return out;
}

const NODE_BY_NAME = invertMap(NODES);
const SERVICE_BY_NAME = invertMap(SERVICES);
const CLASS_BY_NAME = invertMap(CLASSES);
const PRIO_BY_NAME = invertMap(PRIORITIES);
const PARAM_CMD_BY_NAME = invertMap(PARAM_COMMANDS);

function resolveId(val, nameMap, fallback = 0) {
  if (typeof val === 'number' && Number.isFinite(val)) return val & 0xFF;
  if (typeof val !== 'string') return fallback;
  const s = val.trim();
  if (!s) return fallback;
  if (/^0x[0-9a-f]+$/i.test(s)) return parseInt(s, 16) & 0xFF;
  if (/^\d+$/.test(s)) return parseInt(s, 10) & 0xFF;
  const upper = s.toUpperCase();
  if (nameMap.has(upper)) return nameMap.get(upper);
  const hexMatch = upper.match(/0X([0-9A-F]+)/);
  if (hexMatch) return parseInt(hexMatch[1], 16) & 0xFF;
  return fallback;
}

function resolveCommandId(serviceId, val) {
  if (typeof val === 'number' && Number.isFinite(val)) return val & 0xFF;
  if (typeof val !== 'string') return 0;
  const s = val.trim();
  if (!s) return 0;
  if (/^0x[0-9a-f]+$/i.test(s)) return parseInt(s, 16) & 0xFF;
  if (/^\d+$/.test(s)) return parseInt(s, 10) & 0xFF;
  const upper = s.toUpperCase();
  if (PARAM_CMD_BY_NAME.has(upper)) return PARAM_CMD_BY_NAME.get(upper);
  const svcCmds = COMMANDS[serviceId];
  if (svcCmds) {
    for (const [k, name] of Object.entries(svcCmds)) {
      if (name.toUpperCase() === upper) return Number(k);
    }
  }
  const hexMatch = upper.match(/0X([0-9A-F]+)/);
  if (hexMatch) return parseInt(hexMatch[1], 16) & 0xFF;
  return 0;
}

export function hexToBytes(hexStr) {
  if (!hexStr || typeof hexStr !== 'string') return new Uint8Array(0);
  const clean = hexStr.replace(/[^0-9a-fA-F]/g, '');
  const len = Math.min(Math.floor(clean.length / 2), DEOS_MAX_PAYLOAD_LEN);
  const out = new Uint8Array(len);
  for (let i = 0; i < len; i++) {
    out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
  }
  return out;
}

function parseTimestampMs(tsStr, fallbackMs) {
  if (typeof tsStr === 'number' && Number.isFinite(tsStr)) return tsStr;
  if (typeof tsStr !== 'string') return fallbackMs;
  const m = tsStr.trim().match(/^(\d{2}):(\d{2}):(\d{2})(?:\.(\d{1,3}))?$/);
  if (m) {
    return (
      Number(m[1]) * 3600000 +
      Number(m[2]) * 60000 +
      Number(m[3]) * 1000 +
      Number((m[4] || '0').padEnd(3, '0'))
    );
  }
  const parsed = Date.parse(tsStr);
  return Number.isFinite(parsed) ? parsed : fallbackMs;
}

function splitCsvRow(line) {
  const cols = [];
  let cur = '';
  let inQuotes = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (inQuotes) {
      if (ch === '"' && line[i + 1] === '"') {
        cur += '"';
        i++;
      } else if (ch === '"') {
        inQuotes = false;
      } else {
        cur += ch;
      }
    } else if (ch === '"') {
      inQuotes = true;
    } else if (ch === ',') {
      cols.push(cur);
      cur = '';
    } else {
      cur += ch;
    }
  }
  cols.push(cur);
  return cols;
}

/**
 * Convert a CSV log file into canonical DEOS JSONL text first so CSV data
 * flows through the exact same JSONL pipeline and can be exported to SD.
 */
export function csvToJsonl(csvText) {
  const lines = csvText.split(/\r?\n/);
  const outLines = [];
  let headerMap = null;
  let skipped = 0;

  for (let idx = 0; idx < lines.length; idx++) {
    const raw = lines[idx].trim();
    if (!raw) continue;
    const cols = splitCsvRow(raw);

    if (!headerMap) {
      headerMap = new Map();
      cols.forEach((c, i) => headerMap.set(c.trim().toLowerCase(), i));
      if (headerMap.has('source') || headerMap.has('service') || headerMap.has('timestamp')) {
        continue;
      }
      // Headerless fallback assuming standard column order
      headerMap = new Map([
        ['id', 0], ['timestamp', 1], ['priority', 2], ['source', 3],
        ['destination', 4], ['class', 5], ['service', 6], ['command', 7],
        ['seq', 8], ['len', 9], ['summary', 10], ['payload_hex', 11],
      ]);
    }

    const col = (name) => {
      const i = headerMap.get(name);
      return i !== undefined && i < cols.length ? cols[i].trim() : '';
    };

    const src = resolveId(col('source') || col('src'), NODE_BY_NAME, 0);
    const dst = resolveId(col('destination') || col('dst'), NODE_BY_NAME, 0);
    const prio = resolveId(col('priority') || col('prio'), PRIO_BY_NAME, 3);
    const cls = resolveId(col('class') || col('cls'), CLASS_BY_NAME, 2);
    const svc = resolveId(col('service') || col('svc'), SERVICE_BY_NAME, 0);
    const cmd = resolveCommandId(svc, col('command') || col('cmd'));
    const seq = Number(col('seq') || col('sequence')) & 0xFF;
    const hexRaw = col('payload_hex') || col('hex') || col('payload') || '';
    const payload = hexToBytes(hexRaw);
    const tsRaw = col('timestamp') || col('ts_ms') || col('ts');
    const tsMs = parseTimestampMs(tsRaw, idx * 25);

    if (src === 0 && dst === 0 && svc === 0 && cmd === 0 && payload.length === 0) {
      skipped++;
      continue;
    }

    outLines.push(JSON.stringify({
      type: 'csv_import',
      ts_ms: tsMs,
      dir: 'rx',
      prio,
      cls,
      svc,
      src,
      dst,
      cmd,
      seq,
      ver: DEOS_PROTOCOL_VERSION,
      len: payload.length,
      hex: bytesToHex(payload).replaceAll(' ', ''),
    }));
  }

  return {
    jsonlText: outLines.join('\n') + (outLines.length ? '\n' : ''),
    skipped,
  };
}

/**
 * Parse canonical DEOS JSONL (from STM32 /SD:/deos_log.jsonl, Web App export,
 * or csvToJsonl output) into replayable UART-framed entries.
 */
export function parseJsonlLog(jsonlText) {
  const lines = jsonlText.split(/\r?\n/);
  const entries = [];
  let sessions = 0;
  let skipped = 0;

  for (let i = 0; i < lines.length; i++) {
    const raw = lines[i].trim();
    if (!raw) continue;
    let obj;
    try {
      obj = JSON.parse(raw);
    } catch {
      skipped++;
      continue;
    }

    if (obj.type === 'session_start') {
      sessions++;
      continue;
    }

    const src = resolveId(obj.src ?? obj.src_name ?? obj.source, NODE_BY_NAME, 0);
    const dst = resolveId(obj.dst ?? obj.dst_name ?? obj.destination, NODE_BY_NAME, 0);
    const prio = resolveId(obj.prio ?? obj.prio_name ?? obj.priority, PRIO_BY_NAME, 3);
    const cls = resolveId(obj.cls ?? obj.cls_name ?? obj.class, CLASS_BY_NAME, 2);
    const svc = resolveId(obj.svc ?? obj.svc_name ?? obj.service, SERVICE_BY_NAME, 0);
    const cmd = resolveCommandId(svc, obj.cmd ?? obj.cmd_name ?? obj.command);
    const seq = Number(obj.seq ?? obj.sequence ?? 0) & 0xFF;
    const ver = Number(obj.ver ?? obj.version ?? DEOS_PROTOCOL_VERSION) & 0xFF;
    const payload = hexToBytes(obj.hex ?? obj.payload_hex ?? '');
    const tsMs = parseTimestampMs(obj.ts_ms ?? obj.ts, entries.length * 25);

    const uf = encodeUniversalFrame({
      destination: dst,
      source: src,
      priority: prio,
      version: ver,
      messageClass: cls,
      service: svc,
      command: cmd,
      sequence: seq,
      payload,
    });

    entries.push({
      tsMs,
      dir: obj.dir === 'tx' ? 'tx' : 'rx',
      wireBytes: wrapUartFrame(uf, 'ccitt-false'),
    });
  }

  return {
    format: 'JSONL',
    entries,
    sessions: Math.max(1, sessions),
    skipped,
  };
}

/**
 * Serialize captured Web App packet records into canonical DEOS JSONL
 * compatible with STM32 /SD:/deos_log.jsonl.
 */
export function serializeJsonl(packets) {
  const lines = [
    JSON.stringify({
      type: 'session_start',
      ts_ms: Date.now(),
      ver: DEOS_PROTOCOL_VERSION,
    }),
  ];

  for (const r of packets) {
    const m = r.msg;
    lines.push(JSON.stringify({
      ts_ms: r.timeMs,
      dir: 'rx',
      prio: m.priority,
      cls: m.messageClass,
      svc: m.service,
      src: m.source,
      dst: m.destination,
      cmd: m.command,
      seq: m.sequence,
      ver: m.version,
      len: m.payloadLen,
      src_name: r.srcName,
      dst_name: r.dstName,
      svc_name: r.svcName,
      cmd_name: r.cmdName,
      hex: bytesToHex(m.payload).replaceAll(' ', ''),
    }));
  }

  return lines.join('\n') + '\n';
}
