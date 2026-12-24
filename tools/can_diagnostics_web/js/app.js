/**
 * DEOS CAN-FD Diagnostics Web App Controller
 *
 * Connects directly to the STM32 bridge UART via the browser Web Serial API
 * (or runs the built-in Bus Simulator), feeds incoming bytes through
 * UartFrameParser, updates live node/subsystem telemetry, and drives the
 * packet sniffer & fault monitor.
 */

import {
  BRIDGE_FLAG_ACK_REQ,
  BRIDGE_FLAG_NONE,
  CLASSES,
  COMMANDS,
  DEOS_PROTOCOL_VERSION,
  NODES,
  SERVICES,
  UartFrameParser,
  bytesToHex,
  className,
  commandName,
  decodeUniversalFrame,
  encodeSubscribePayload,
  encodeUniversalFrame,
  encodeUnsubscribePayload,
  hex,
  nodeName,
  priorityInfo,
  serviceName,
  stateName,
  wrapUartFrame,
} from './deos_protocol.js?v=3';
import { DeosBusSimulator } from './simulator.js?v=3';
import { csvToJsonl, parseJsonlLog, serializeJsonl } from './log_io.js?v=3';
import {
  DeosOtaEngine,
  bytesToHexCompact,
  computeSha256,
  inspectMcubootHeader,
  parseFirmwareFile,
} from './ota_engine.js?v=3';

const MAX_PACKETS = 1500;
const MAX_VISIBLE_ROWS = 400;
const MAX_FAULTS = 300;
const NODE_STALE_MS = 3500;

/* ---------------- State ---------------- */
const state = {
  mode: 'disconnected', // 'disconnected' | 'serial' | 'demo'
  paused: false,
  nextId: 1,
  txSeq: 0,
  totalFrames: 0,
  crcErrors: 0,
  fpsTimestamps: [],
  packets: [],
  pendingRows: [],
  selectedPacketId: null,
  faults: [],
  subscriptions: [],
  nodes: new Map(), // nodeId -> { id, stateCode, count, lastSeen }
  telemetry: {
    bms: null,
    traction: null,
    steering: null,
    brake: null,
    imu: null,
    lighting: null,
    calibration: null,
  },
  dirty: {
    kpis: false,
    nodes: false,
    telemetry: false,
    tableRebuild: false,
    faults: false,
    subs: false,
  },
  filters: {
    node: '',
    service: '',
    msgClass: '',
    search: '',
  },
  serial: {
    port: null,
    reader: null,
    closing: false,
  },
  replay: {
    entries: [],
    filename: '',
    format: 'JSONL',
    sessions: 1,
    timer: null,
    index: 0,
  },
};

/* ---------------- DOM Refs ---------------- */
const $ = (id) => document.getElementById(id);

const els = {
  connPill: $('conn-pill'),
  connLabel: $('conn-label'),
  baudSelect: $('baud-select'),
  crcSelect: $('crc-select'),
  btnConnect: $('btn-connect'),
  btnDemo: $('btn-demo'),
  btnImport: $('btn-import'),
  fileImport: $('file-import'),
  btnPause: $('btn-pause'),
  btnClear: $('btn-clear'),
  btnExportJsonl: $('btn-export-jsonl'),
  btnExport: $('btn-export'),
  btnWiring: $('btn-wiring'),
  serialWarn: $('serial-warn'),

  replayBar: $('replay-bar'),
  replayFormat: $('replay-format'),
  replayFilename: $('replay-filename'),
  replayMeta: $('replay-meta'),
  btnReplayAll: $('btn-replay-all'),
  btnReplay1x: $('btn-replay-1x'),
  btnReplay5x: $('btn-replay-5x'),
  btnReplayStop: $('btn-replay-stop'),

  kpiTotal: $('kpi-total'),
  kpiFps: $('kpi-fps'),
  kpiNodes: $('kpi-nodes'),
  kpiFaults: $('kpi-faults'),
  kpiCrc: $('kpi-crc'),
  badgeSniffer: $('badge-sniffer'),
  badgeFaults: $('badge-faults'),
  badgeSubs: $('badge-subs'),

  faultNodeSelect: $('fault-node-select'),
  btnFaultRefresh: $('btn-fault-refresh'),
  faultStatus: $('fault-status'),

  subTxBadge: $('sub-tx-badge'),
  subNode: $('sub-node'),
  subService: $('sub-service'),
  subCommand: $('sub-command'),
  subInterval: $('sub-interval'),
  subTtl: $('sub-ttl'),
  btnSubSend: $('btn-sub-send'),
  subStatus: $('sub-status'),
  subsTbody: $('subs-tbody'),

  nodeGrid: $('node-grid'),
  snifferScroll: $('sniffer-scroll'),
  snifferTbody: $('sniffer-tbody'),
  faultsTbody: $('faults-tbody'),
  inspId: $('insp-id'),
  inspectorBody: $('inspector-body'),

  filterNode: $('filter-node'),
  filterService: $('filter-service'),
  filterClass: $('filter-class'),
  filterSearch: $('filter-search'),
  chkAutoscroll: $('chk-autoscroll'),

  wiringDialog: $('wiring-dialog'),
  btnCloseWiring: $('btn-close-wiring'),
};

/* ---------------- Protocol Parser & Simulator ---------------- */
const parser = new UartFrameParser({
  crcMode: els.crcSelect.value,
  onFrame: handleFramedPacket,
  onCrcError: () => {
    state.crcErrors++;
    state.dirty.kpis = true;
    scheduleRender();
  },
});

const simulator = new DeosBusSimulator((bytes) => {
  if (!state.paused) {
    parser.feed(bytes);
  }
});

/* ---------------- Helpers ---------------- */
function formatTime(date) {
  const hh = String(date.getHours()).padStart(2, '0');
  const mm = String(date.getMinutes()).padStart(2, '0');
  const ss = String(date.getSeconds()).padStart(2, '0');
  const ms = String(date.getMilliseconds()).padStart(3, '0');
  return `${hh}:${mm}:${ss}.${ms}`;
}

function el(tag, classNameStr, text) {
  const node = document.createElement(tag);
  if (classNameStr) node.className = classNameStr;
  if (text !== undefined) node.textContent = text;
  return node;
}

function setBadge(target, text, level) {
  target.textContent = text;
  target.className = `badge badge-${level}`;
}

function stateBadgeLevel(st) {
  if (st === 0x03 || st === 0x02) return 'ok';
  if (st === 0x04) return 'info';
  if (st === 0x01 || st === 0x05) return 'warn';
  if (st === 0x06) return 'danger';
  return 'muted';
}

function severityLevel(code) {
  if (code === 0x04) return 'critical';
  if (code === 0x03) return 'danger';
  if (code === 0x02) return 'warn';
  return 'info';
}

/* ---------------- Incoming Packet Pipeline ---------------- */
function handleFramedPacket(frameEvt) {
  if (state.paused) return;

  const { msg, error } = decodeUniversalFrame(frameEvt.payloadBytes);
  if (error || !msg) return;

  const now = Date.now();
  const timestamp = formatTime(new Date(now));

  const record = {
    id: state.nextId++,
    timeMs: now,
    timestamp,
    flag: frameEvt.flag,
    crc: frameEvt.crc,
    crcVariant: frameEvt.crcVariant,
    wireBytes: frameEvt.wireBytes,
    msg,
    srcName: nodeName(msg.source),
    dstName: nodeName(msg.destination),
    clsName: className(msg.messageClass),
    svcName: serviceName(msg.service),
    cmdName: commandName(msg.service, msg.command),
    prio: priorityInfo(msg.priority),
  };

  state.totalFrames++;
  state.fpsTimestamps.push(now);

  state.packets.push(record);
  if (state.packets.length > MAX_PACKETS) {
    state.packets.shift();
  }

  // Track source node activity
  let nodeEntry = state.nodes.get(msg.source);
  if (!nodeEntry) {
    nodeEntry = { id: msg.source, stateCode: null, count: 0, lastSeen: now };
    state.nodes.set(msg.source, nodeEntry);
  }
  nodeEntry.count++;
  nodeEntry.lastSeen = now;

  // Deliver OTA / MODE responses directly to the OTA engine
  if (otaEngine.handleResponse(msg)) {
    state.dirty.kpis = true;
    state.dirty.nodes = true;
    scheduleRender();
    return;
  }

  // Update telemetry & faults from decoded payloads
  const dec = msg.decoded;
  if (dec) {
    switch (dec.kind) {
      case 'heartbeat':
      case 'state':
        if (dec.rawValues?.state !== undefined) {
          nodeEntry.stateCode = dec.rawValues.state;
        }
        break;
      case 'bms_status':
        state.telemetry.bms = { source: record.srcName, ...dec.rawValues };
        state.dirty.telemetry = true;
        break;
      case 'traction_status':
        state.telemetry.traction = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'steering_status':
        state.telemetry.steering = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'brake_status':
        state.telemetry.brake = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'imu_data':
        state.telemetry.imu = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'lighting_status':
        state.telemetry.lighting = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'cal_status':
        state.telemetry.calibration = dec.rawValues;
        state.dirty.telemetry = true;
        break;
      case 'fault': {
        const rv = dec.rawValues;
        if (!rv) break;
        if (rv.faultId === 0) {
          els.faultStatus.textContent = `Fault list complete from ${record.srcName} (${hex(msg.source)})`;
          break;
        }
        state.faults.unshift({
          timestamp,
          nodeId: msg.source,
          node: record.srcName,
          ...rv,
        });
        if (state.faults.length > MAX_FAULTS) state.faults.pop();
        state.dirty.faults = true;
        break;
      }
      case 'subscribe_resp': {
        const rv = dec.rawValues;
        if (rv) {
          if (rv.resultCode === 0) {
            const existing = state.subscriptions.find(
              (s) => s.node === msg.source && s.service === rv.targetService && s.command === rv.targetCommand,
            );
            if (existing) {
              existing.interval = rv.actualIntervalMs;
            } else {
              state.subscriptions.push({
                node: msg.source,
                service: rv.targetService,
                command: rv.targetCommand,
                interval: rv.actualIntervalMs,
              });
            }
            state.dirty.subs = true;
          }
          const intervalLabel = rv.actualIntervalMs === 0xFFFF ? '0xFFFF (On-Change)' : `${rv.actualIntervalMs} ms`;
          els.subStatus.textContent = `SUBSCRIBE response from ${record.srcName}: ${rv.result} (${intervalLabel})`;
        }
        break;
      }
    }
  }

  if (matchesFilter(record)) {
    state.pendingRows.push(record);
  }

  state.dirty.kpis = true;
  state.dirty.nodes = true;
  scheduleRender();
}

function matchesFilter(rec) {
  const { node, service, msgClass, search } = state.filters;
  if (node !== '') {
    const id = Number(node);
    if (rec.msg.source !== id && rec.msg.destination !== id) return false;
  }
  if (service !== '' && rec.msg.service !== Number(service)) return false;
  if (msgClass !== '' && rec.msg.messageClass !== Number(msgClass)) return false;
  if (search !== '') {
    const q = search.toLowerCase();
    const hay = `${rec.srcName} ${rec.dstName} ${rec.svcName} ${rec.cmdName} ${rec.clsName} ${rec.msg.decoded.summary} ${bytesToHex(rec.msg.payload)}`.toLowerCase();
    if (!hay.includes(q)) return false;
  }
  return true;
}

/* ---------------- Rendering (rAF Batched) ---------------- */
let rafScheduled = false;
function scheduleRender() {
  if (rafScheduled) return;
  rafScheduled = true;
  requestAnimationFrame(() => {
    rafScheduled = false;
    renderFrame();
  });
}

function renderFrame() {
  if (state.dirty.kpis) {
    renderKpis();
    state.dirty.kpis = false;
  }
  if (state.dirty.nodes) {
    renderNodes();
    state.dirty.nodes = false;
  }
  if (state.dirty.telemetry) {
    renderTelemetry();
    state.dirty.telemetry = false;
  }
  if (state.dirty.faults) {
    renderFaults();
    state.dirty.faults = false;
  }
  if (state.dirty.subs) {
    renderSubscriptions();
    state.dirty.subs = false;
  }
  if (state.dirty.tableRebuild) {
    rebuildSnifferTable();
    state.dirty.tableRebuild = false;
    state.pendingRows.length = 0;
  } else if (state.pendingRows.length > 0) {
    appendPendingRows();
  }
}

function renderKpis() {
  const cutoff = Date.now() - 1000;
  while (state.fpsTimestamps.length > 0 && state.fpsTimestamps[0] < cutoff) {
    state.fpsTimestamps.shift();
  }
  const fps = state.fpsTimestamps.length;

  els.kpiTotal.textContent = state.totalFrames.toLocaleString();
  els.kpiFps.textContent = '';
  els.kpiFps.append(String(fps), ' ', el('small', '', 'fps'));
  els.kpiNodes.textContent = String(state.nodes.size);
  els.kpiFaults.textContent = String(state.faults.length);
  els.kpiFaults.classList.toggle('is-danger', state.faults.length > 0);
  els.kpiCrc.textContent = String(state.crcErrors);
  els.kpiCrc.classList.toggle('is-danger', state.crcErrors > 0);

  els.badgeSniffer.textContent = String(state.packets.length);
  els.badgeFaults.textContent = String(state.faults.length);
}

function renderNodes() {
  const now = Date.now();
  els.nodeGrid.textContent = '';

  if (state.nodes.size === 0) {
    const empty = el('div', 'empty-card');
    empty.append('Waiting for traffic\u2026 Click ', el('strong', '', 'Connect Serial'), ' or ', el('strong', '', 'Demo Bus'), '.');
    els.nodeGrid.append(empty);
    return;
  }

  const sorted = [...state.nodes.values()].sort((a, b) => a.id - b.id);
  const frag = document.createDocumentFragment();

  for (const n of sorted) {
    const ageMs = now - n.lastSeen;
    const isStale = ageMs > NODE_STALE_MS;
    const card = el('div', `node-card${isStale ? ' is-stale' : ''}`);
    card.title = `Click to inspect & refresh faults for ${nodeName(n.id)}`;
    card.addEventListener('click', () => openNodeFaults(n.id));

    const top = el('div', 'node-top');
    const titleWrap = el('div');
    titleWrap.append(
      el('div', 'node-name', nodeName(n.id)),
      el('div', 'node-id', hex(n.id)),
    );

    const badge = el('span');
    if (n.stateCode !== null) {
      setBadge(badge, stateName(n.stateCode), stateBadgeLevel(n.stateCode));
    } else {
      setBadge(badge, isStale ? 'STALE' : 'ONLINE', isStale ? 'muted' : 'info');
    }

    top.append(titleWrap, badge);

    const meta = el('div', 'node-meta');
    meta.append(
      el('span', '', `${n.count} msgs`),
      el('span', '', `${(ageMs / 1000).toFixed(1)}s ago`),
    );

    card.append(top, meta);
    frag.append(card);
  }
  els.nodeGrid.append(frag);
}

function renderTelemetry() {
  const { bms, traction, steering, brake, imu, lighting, calibration } = state.telemetry;

  if (bms) {
    setBadge($('bms-source'), bms.source, 'ok');
    $('bms-voltage').textContent = bms.packV.toFixed(2);
    $('bms-current').textContent = `${bms.packI.toFixed(1)} A`;
    $('bms-temp').textContent = `${bms.temp.toFixed(1)} °C`;
    $('bms-soc').textContent = `${bms.soc.toFixed(1)} %`;
    $('bms-soc-bar').style.width = `${Math.max(0, Math.min(100, bms.soc))}%`;
    $('bms-min-cell').textContent = `${bms.minCell.toFixed(3)} V`;
    $('bms-max-cell').textContent = `${bms.maxCell.toFixed(3)} V`;
    $('bms-delta').textContent = `${bms.deltaMv} mV`;
    $('bms-cells').textContent = String(bms.cells);
  }

  if (traction) {
    const dir = traction.speed > 0.005 ? 'FWD' : traction.speed < -0.005 ? 'REV' : 'STOP';
    setBadge($('trac-gear'), dir, dir === 'FWD' ? 'ok' : dir === 'REV' ? 'warn' : 'info');
    $('trac-speed').textContent = traction.speed.toFixed(3);
    $('trac-current').textContent = `${traction.current.toFixed(1)} A`;
    $('trac-slip').textContent = traction.slip ? 'SLIP' : 'OK';
    $('trac-mot-temp').textContent = `${traction.motTemp.toFixed(1)} °C`;
    $('trac-inv-temp').textContent = `${traction.invTemp.toFixed(1)} °C`;
  }

  if (steering) {
    setBadge($('steer-track'), steering.tracking ? 'TRACKING' : 'OPEN', steering.tracking ? 'ok' : 'warn');
    $('steer-angle').textContent = `${steering.angle >= 0 ? '+' : ''}${steering.angle.toFixed(2)}`;
    $('steer-yaw').textContent = `${steering.yaw.toFixed(2)} °/s`;
    $('steer-current').textContent = `${steering.current.toFixed(1)} A`;
    $('steer-temp').textContent = `${steering.temp.toFixed(1)} °C`;
    const pct = Math.max(0, Math.min(100, 50 + (steering.angle / 45) * 50));
    $('steer-thumb').style.left = `${pct}%`;
  }

  if (brake) {
    const label = brake.park ? 'PARK' : brake.active ? 'BRAKING' : 'IDLE';
    setBadge($('brake-state'), label, brake.active ? 'warn' : 'ok');
    $('brake-force').textContent = String(brake.force);
    $('brake-pos').textContent = `${brake.pos.toFixed(2)} mm`;
    $('brake-current').textContent = `${brake.current.toFixed(1)} A`;
    $('brake-decel').textContent = `${brake.decel.toFixed(2)} m/s²`;
    $('brake-park').textContent = brake.park ? 'ENGAGED' : 'RELEASED';
  }

  if (imu) {
    setBadge($('imu-badge'), 'LIVE', 'ok');
    $('imu-accel').textContent = `X: ${imu.ax.toFixed(2)}  Y: ${imu.ay.toFixed(2)}  Z: ${imu.az.toFixed(2)}`;
    $('imu-gyro').textContent = `X: ${imu.gx.toFixed(2)}  Y: ${imu.gy.toFixed(2)}  Z: ${imu.gz.toFixed(2)}`;
    $('imu-mag').textContent = `X: ${imu.mx}  Y: ${imu.my}  Z: ${imu.mz}`;
  }

  if (lighting) {
    const applyLight = (id, st) => {
      const node = $(id);
      node.className = 'light-pill';
      if (st === 'ON') node.classList.add('is-on');
      else if (st === 'BLINKING') node.classList.add('is-blinking');
      else if (st === 'FAULT') node.classList.add('is-fault');
    };
    applyLight('light-head', lighting.head);
    applyLight('light-brake', lighting.brake);
    applyLight('light-left', lighting.left);
    applyLight('light-right', lighting.right);
    applyLight('light-hazard', lighting.hazard);
  }

  if (calibration) {
    const lvl = calibration.calState === 'SAVED' ? 'ok'
      : calibration.calState === 'FAILED' ? 'danger'
      : calibration.calState === 'IN_PROGRESS' ? 'info' : 'muted';
    setBadge($('cal-badge'), calibration.calState, lvl);
    $('cal-routine').textContent = calibration.routine;
    $('cal-pct').textContent = `${calibration.progress}%`;
    $('cal-bar').style.width = `${Math.max(0, Math.min(100, calibration.progress))}%`;
  }
}

function buildPacketRow(rec) {
  const tr = document.createElement('tr');
  tr.dataset.id = String(rec.id);
  if (rec.id === state.selectedPacketId) tr.classList.add('is-selected');

  const tdPrio = el('td');
  tdPrio.append(el('span', `badge badge-${rec.prio.level}`, rec.prio.short));

  tr.append(
    el('td', 'mono', String(rec.id)),
    el('td', 'mono', rec.timestamp),
    tdPrio,
    el('td', 'mono', `${rec.srcName} \u2192 ${rec.dstName}`),
    el('td', '', rec.clsName),
    el('td', '', rec.svcName),
    el('td', 'mono', rec.cmdName),
    el('td', 'mono', String(rec.msg.sequence)),
    el('td', 'mono', String(rec.msg.payloadLen)),
    el('td', 'mono summary-cell', rec.msg.decoded.summary),
  );
  return tr;
}

function appendPendingRows() {
  const frag = document.createDocumentFragment();
  for (const rec of state.pendingRows) {
    frag.append(buildPacketRow(rec));
  }
  state.pendingRows.length = 0;

  els.snifferTbody.append(frag);

  while (els.snifferTbody.rows.length > MAX_VISIBLE_ROWS) {
    els.snifferTbody.deleteRow(0);
  }

  if (els.chkAutoscroll.checked) {
    els.snifferScroll.scrollTop = els.snifferScroll.scrollHeight;
  }
}

function rebuildSnifferTable() {
  els.snifferTbody.textContent = '';
  const filtered = state.packets.filter(matchesFilter);
  const slice = filtered.slice(-MAX_VISIBLE_ROWS);
  const frag = document.createDocumentFragment();
  for (const rec of slice) {
    frag.append(buildPacketRow(rec));
  }
  els.snifferTbody.append(frag);

  if (els.chkAutoscroll.checked) {
    els.snifferScroll.scrollTop = els.snifferScroll.scrollHeight;
  }
}

function renderInspector(rec) {
  state.selectedPacketId = rec ? rec.id : null;
  els.inspectorBody.textContent = '';

  if (!rec) {
    setBadge(els.inspId, 'Select a row', 'muted');
    els.inspectorBody.append(
      el('p', 'muted-text', 'Click any packet row in the stream to inspect its Universal Frame header, decoded fields, raw payload, and UART CRC-16 wire bytes.'),
    );
    return;
  }

  setBadge(els.inspId, `#${rec.id} · CRC OK`, 'ok');

  const addSection = (title, contentNode) => {
    const sec = el('div', 'insp-section');
    sec.append(el('h4', '', title), contentNode);
    els.inspectorBody.append(sec);
  };

  const makeKv = (entries) => {
    const dl = el('dl', 'insp-grid');
    for (const [k, v] of entries) {
      dl.append(el('dt', '', k), el('dd', '', String(v)));
    }
    return dl;
  };

  const m = rec.msg;
  addSection('Universal Frame Header (9 B)', makeKv([
    ['Timestamp', rec.timestamp],
    ['Source', `${rec.srcName} (${hex(m.source)})`],
    ['Destination', `${rec.dstName} (${hex(m.destination)})`],
    ['Priority', `${rec.prio.name} (${m.priority})`],
    ['Version', hex(m.version)],
    ['Class', `${rec.clsName} (${hex(m.messageClass, 1)})`],
    ['Service', `${rec.svcName} (${hex(m.service)})`],
    ['Command', `${rec.cmdName} (${hex(m.command)})`],
    ['Sequence', m.sequence],
    ['Payload Len', `${m.payloadLen} B`],
  ]));

  const fieldEntries = Object.entries(m.decoded.fields || {});
  if (fieldEntries.length > 0) {
    addSection('Decoded Payload', makeKv(fieldEntries));
  }

  addSection('Payload Hex', el('pre', 'hex-box', m.payloadLen > 0 ? bytesToHex(m.payload) : '(empty)'));
  addSection(
    `UART Wire Frame (${rec.wireBytes.length} B · flag=${hex(rec.flag)} · ${rec.crcVariant})`,
    el('pre', 'hex-box', bytesToHex(rec.wireBytes)),
  );
}

function renderFaults() {
  els.faultsTbody.textContent = '';
  const selectedNode = Number(els.faultNodeSelect.value);
  const visibleFaults = selectedNode === 0xFE
    ? state.faults
    : state.faults.filter((f) => f.nodeId === selectedNode);

  if (visibleFaults.length === 0) {
    const tr = el('tr');
    const msg = selectedNode === 0xFE
      ? 'No fault frames received yet.'
      : `No fault frames for ${nodeName(selectedNode)} (${hex(selectedNode)}).`;
    const td = el('td', 'empty-cell', msg);
    td.colSpan = 8;
    tr.append(td);
    els.faultsTbody.append(tr);
    return;
  }

  const frag = document.createDocumentFragment();
  for (const f of visibleFaults) {
    const tr = el('tr');
    const tdSev = el('td');
    tdSev.append(el('span', `badge badge-${severityLevel(f.severityCode)}`, f.severity));

    tr.append(
      el('td', 'mono', f.timestamp),
      el('td', 'mono', f.node),
      el('td', 'mono', hex(f.faultId, 4)),
      el('td', 'mono', f.name),
      tdSev,
      el('td', '', f.state),
      el('td', 'mono', String(f.count)),
      el('td', 'mono', String(f.lastTimeMs)),
    );
    frag.append(tr);
  }
  els.faultsTbody.append(frag);
}

async function refreshFaultsForNode(targetNode = Number(els.faultNodeSelect.value)) {
  if (targetNode === 0xFE) {
    state.faults.length = 0;
  } else {
    state.faults = state.faults.filter((f) => f.nodeId !== targetNode);
  }
  state.dirty.faults = true;
  state.dirty.kpis = true;
  scheduleRender();

  try {
    await sendDeosFrame({
      destination: targetNode,
      service: 0x01, // DIAGNOSTIC
      command: 0x01, // FAULTS
      messageClass: 0x4, // REQUEST
      priority: 6,       // LOW
      ack: true,
    });
    const label = targetNode === 0xFE ? 'All Nodes (0xFE sweep)' : `${nodeName(targetNode)} (${hex(targetNode)})`;
    els.faultStatus.textContent = `Requested FAULTS -> ${label}`;
  } catch (err) {
    els.faultStatus.textContent = `Fault refresh failed: ${err.message || err}`;
  }
}

function switchTab(view) {
  document.querySelectorAll('.tab').forEach((b) => {
    const active = b.dataset.view === view;
    b.classList.toggle('is-active', active);
    b.setAttribute('aria-selected', String(active));
  });
  document.querySelectorAll('.view').forEach((sec) => {
    const match = sec.id === `view-${view}`;
    sec.classList.toggle('is-active', match);
    sec.hidden = !match;
  });
}

function openNodeFaults(nodeId) {
  const optExists = [...els.faultNodeSelect.options].some((o) => Number(o.value) === nodeId);
  if (!optExists) {
    const opt = document.createElement('option');
    opt.value = String(nodeId);
    opt.textContent = `${hex(nodeId)} - ${nodeName(nodeId)}`;
    els.faultNodeSelect.append(opt);
  }
  els.faultNodeSelect.value = String(nodeId);
  renderFaults();
  switchTab('faults');
  if (state.mode === 'serial') {
    refreshFaultsForNode(nodeId);
  } else {
    els.faultStatus.textContent = `Showing faults for ${nodeName(nodeId)} (${hex(nodeId)}). Connect Serial to query live.`;
  }
}

/* ---------------- Subscriptions & Web Serial TX (DEOS v2.0) ---------------- */
const PREFERRED_SUB_CMD = {
  0x00: 0x04, // SYSTEM -> HEARTBEAT
  0x02: 0x01, // CALIBRATION -> STATUS
  0x05: 0x01, // TRACTION -> STATUS
  0x06: 0x01, // STEERING -> STATUS
  0x07: 0x01, // BRAKE -> STATUS
  0x08: 0x01, // BMS -> STATUS
  0x09: 0x01, // IMU -> ALL_DATA
  0x0A: 0x01, // LIGHTING -> STATUS
};

const CARD_TARGETS = {
  bms:      { node: 0x20, service: 0x08, pollCmd: 0x01, subCmd: 0x01 }, // BMS_MAIN -> STATUS
  traction: { node: 0x10, service: 0x05, pollCmd: 0x01, subCmd: 0x01 }, // TRACTION -> STATUS
  steering: { node: 0x11, service: 0x06, pollCmd: 0x01, subCmd: 0x01 }, // STEERING -> STATUS
  brake:    { node: 0x12, service: 0x07, pollCmd: 0x01, subCmd: 0x01 }, // BRAKE -> STATUS
  imu:      { node: 0x13, service: 0x09, pollCmd: 0x01, subCmd: 0x01 }, // IMU -> ALL_DATA
  lighting: { node: 0x01, service: 0x0A, pollCmd: 0x01, subCmd: 0x01 }, // MAIN_STM32 -> STATUS
};

function populateSubCommandOptions() {
  const svcId = Number(els.subService.value);
  const cmds = COMMANDS[svcId] || {};
  els.subCommand.textContent = '';
  for (const [cid, cname] of Object.entries(cmds)) {
    const opt = document.createElement('option');
    opt.value = cid;
    opt.textContent = `${hex(Number(cid))} - ${cname}`;
    els.subCommand.append(opt);
  }
  const preferred = PREFERRED_SUB_CMD[svcId];
  if (preferred !== undefined && cmds[preferred] !== undefined) {
    els.subCommand.value = String(preferred);
  }
}

function syncCardSubButtons() {
  document.querySelectorAll('.card-sub').forEach((btn) => {
    const cfg = CARD_TARGETS[btn.dataset.sub];
    if (!cfg) return;
    const active = state.subscriptions.some(
      (s) => s.node === cfg.node && s.service === cfg.service && s.command === cfg.subCmd,
    );
    btn.textContent = active ? 'Unsub' : 'Sub';
    btn.classList.toggle('is-active', active);
  });
}

function renderSubscriptions() {
  els.badgeSubs.textContent = String(state.subscriptions.length);
  syncCardSubButtons();
  els.subsTbody.textContent = '';
  if (state.subscriptions.length === 0) {
    const tr = el('tr');
    const td = el('td', 'empty-cell', 'No active subscriptions opened from this UI.');
    td.colSpan = 6;
    tr.append(td);
    els.subsTbody.append(tr);
    return;
  }

  const frag = document.createDocumentFragment();
  state.subscriptions.forEach((sub, idx) => {
    const tr = el('tr');
    const intervalText = sub.interval === 0xFFFF ? 'On-Change (0xFFFF)' : `${sub.interval} ms`;
    const tdStatus = el('td');
    tdStatus.append(el('span', 'badge badge-ok', 'ACTIVE'));
    const tdAct = el('td');
    const btn = el('button', 'btn btn-ghost', 'Unsubscribe');
    btn.type = 'button';
    btn.addEventListener('click', () => sendUnsubscribe(idx));
    tdAct.append(btn);

    tr.append(
      el('td', 'mono', `${nodeName(sub.node)} (${hex(sub.node)})`),
      el('td', 'mono', `${serviceName(sub.service)} (${hex(sub.service)})`),
      el('td', 'mono', `${commandName(sub.service, sub.command)} (${hex(sub.command)})`),
      el('td', 'mono', intervalText),
      tdStatus,
      tdAct,
    );
    frag.append(tr);
  });
  els.subsTbody.append(frag);
}

async function sendDeosFrame({
  destination,
  source = 0xF0, // DEOS_NODE_DIAG_TOOL
  service,
  command,
  messageClass = 0x4, // REQUEST
  priority = 4,       // CONFIG
  payload = new Uint8Array(0),
  ack = true,
}) {
  if (state.mode === 'demo') {
    const handled = simulator.handleOutgoing({
      destination,
      source,
      service,
      command,
      messageClass,
      payload,
    });
    if (!handled) {
      throw new Error(`Demo simulator does not handle svc=${hex(service)} cmd=${hex(command)}`);
    }
    return;
  }
  if (state.mode !== 'serial' || !state.serial.port?.writable) {
    throw new Error('Serial port is not connected');
  }
  state.txSeq = (state.txSeq + 1) & 0xFF;
  const uf = encodeUniversalFrame({
    destination,
    source,
    priority,
    version: DEOS_PROTOCOL_VERSION,
    messageClass,
    service,
    command,
    sequence: state.txSeq,
    payload,
  });
  const crcVariant = els.crcSelect.value === 'zephyr' ? 'zephyr' : 'ccitt-false';
  const wire = wrapUartFrame(uf, crcVariant, ack ? BRIDGE_FLAG_ACK_REQ : BRIDGE_FLAG_NONE);
  const writer = state.serial.port.writable.getWriter();
  try {
    await writer.write(wire);
  } finally {
    writer.releaseLock();
  }
}

async function pollCardTarget(key) {
  const cfg = CARD_TARGETS[key];
  if (!cfg) return;
  try {
    await sendDeosFrame({
      destination: cfg.node,
      service: cfg.service,
      command: cfg.pollCmd,
      messageClass: 0x4, // REQUEST
      priority: 3,       // STATUS
      ack: true,
    });
    els.subStatus.textContent = `Polled ${nodeName(cfg.node)} (${serviceName(cfg.service)}/${commandName(cfg.service, cfg.pollCmd)})`;
  } catch (err) {
    els.subStatus.textContent = `Poll failed: ${err.message || err}`;
  }
}

async function toggleCardSubscription(key) {
  const cfg = CARD_TARGETS[key];
  if (!cfg) return;
  const existingIdx = state.subscriptions.findIndex(
    (s) => s.node === cfg.node && s.service === cfg.service && s.command === cfg.subCmd,
  );
  if (existingIdx !== -1) {
    await sendUnsubscribe(existingIdx);
    return;
  }

  const intervalMs = Math.max(1, Math.min(65535, Number(els.subInterval.value) || 100));
  const leaseTtlS = Math.max(0, Math.min(65535, Number(els.subTtl.value) || 0));
  try {
    const payload = encodeSubscribePayload({
      targetService: cfg.service,
      targetCommand: cfg.subCmd,
      intervalMs,
      leaseTtlS,
    });
    await sendDeosFrame({
      destination: cfg.node,
      service: 0x00, // SYSTEM
      command: 0x06, // SUBSCRIBE
      payload,
      ack: true,
    });
    els.subStatus.textContent = `Sent SUBSCRIBE -> ${nodeName(cfg.node)} (${serviceName(cfg.service)}/${commandName(cfg.service, cfg.subCmd)} @ ${intervalMs === 0xFFFF ? 'On-Change' : `${intervalMs} ms`})`;
  } catch (err) {
    els.subStatus.textContent = `TX failed: ${err.message || err}`;
  }
}

async function sendSubscribe() {
  const destination = Number(els.subNode.value);
  const targetService = Number(els.subService.value);
  const targetCommand = Number(els.subCommand.value);
  const intervalMs = Math.max(1, Math.min(65535, Number(els.subInterval.value) || 100));
  const leaseTtlS = Math.max(0, Math.min(65535, Number(els.subTtl.value) || 0));

  try {
    const payload = encodeSubscribePayload({ targetService, targetCommand, intervalMs, leaseTtlS });
    await sendDeosFrame({
      destination,
      service: 0x00, // SYSTEM
      command: 0x06, // SUBSCRIBE
      payload,
      ack: true,
    });
    els.subStatus.textContent = `Sent SUBSCRIBE -> ${nodeName(destination)} (${serviceName(targetService)}/${commandName(targetService, targetCommand)} @ ${intervalMs === 0xFFFF ? 'On-Change' : `${intervalMs} ms`})`;
  } catch (err) {
    els.subStatus.textContent = `TX failed: ${err.message || err}`;
  }
}

async function sendUnsubscribe(idx) {
  const sub = state.subscriptions[idx];
  if (!sub) return;
  try {
    const payload = encodeUnsubscribePayload({
      targetService: sub.service,
      targetCommand: sub.command,
    });
    await sendDeosFrame({
      destination: sub.node,
      service: 0x00, // SYSTEM
      command: 0x07, // UNSUBSCRIBE
      payload,
      ack: true,
    });
    state.subscriptions.splice(idx, 1);
    renderSubscriptions();
    els.subStatus.textContent = `Sent UNSUBSCRIBE -> ${nodeName(sub.node)} (${serviceName(sub.service)}/${commandName(sub.service, sub.command)})`;
  } catch (err) {
    els.subStatus.textContent = `TX failed: ${err.message || err}`;
  }
}

/* ---------------- Connection & Controls ---------------- */
function updateConnectionUi() {
  const isLive = state.mode !== 'disconnected';
  els.btnPause.disabled = !isLive;
  els.btnPause.textContent = state.paused ? 'Resume' : 'Pause';

  if (state.paused && isLive) {
    els.connPill.dataset.state = 'paused';
    els.connLabel.textContent = 'Paused';
  } else if (state.mode === 'serial') {
    els.connPill.dataset.state = 'connected';
    els.connLabel.textContent = `Serial (${els.baudSelect.value})`;
  } else if (state.mode === 'demo') {
    els.connPill.dataset.state = 'demo';
    els.connLabel.textContent = 'Demo Bus';
  } else {
    els.connPill.dataset.state = 'disconnected';
    els.connLabel.textContent = 'Disconnected';
  }

  els.btnConnect.textContent = state.mode === 'serial' ? 'Disconnect' : 'Connect Serial';
  els.btnConnect.classList.toggle('is-connected', state.mode === 'serial');
  els.btnDemo.textContent = state.mode === 'demo' ? 'Stop Demo' : 'Demo Bus';
  els.btnDemo.classList.toggle('is-active', state.mode === 'demo');
  els.baudSelect.disabled = state.mode === 'serial';
  els.btnSubSend.disabled = state.mode !== 'serial';
  els.btnFaultRefresh.disabled = state.mode !== 'serial';
  document.querySelectorAll('.card-refresh, .card-sub').forEach((btn) => {
    btn.disabled = state.mode !== 'serial';
  });
  setBadge(els.subTxBadge, state.mode === 'serial' ? 'SERIAL READY' : 'DISCONNECTED', state.mode === 'serial' ? 'ok' : 'muted');
  const otaConnected = state.mode === 'serial' || state.mode === 'demo';
  document.querySelectorAll('.ota-btn').forEach((btn) => {
    btn.disabled = !otaConnected;
  });
  const otaModeBadge = $('ota-mode-badge');
  if (otaModeBadge) {
    setBadge(otaModeBadge, state.mode === 'serial' ? 'SERIAL READY' : (state.mode === 'demo' ? 'DEMO SIM' : 'DISCONNECTED'), state.mode === 'serial' ? 'ok' : (state.mode === 'demo' ? 'info' : 'muted'));
  }
}

async function disconnectSerial() {
  state.serial.closing = true;
  try {
    if (state.serial.reader) {
      await state.serial.reader.cancel();
    }
  } catch {
    // ignore cancel errors during teardown
  }
  try {
    if (state.serial.port) {
      await state.serial.port.close();
    }
  } catch {
    // ignore close errors
  }
  state.serial.reader = null;
  state.serial.port = null;
  state.serial.closing = false;
  if (state.mode === 'serial') {
    state.mode = 'disconnected';
    state.paused = false;
    updateConnectionUi();
  }
}

async function connectSerial() {
  if (!('serial' in navigator)) {
    els.serialWarn.hidden = false;
    return;
  }

  if (state.mode === 'demo') {
    simulator.stop();
  }

  try {
    const port = await navigator.serial.requestPort();
    const baudRate = Number(els.baudSelect.value) || 115200;
    await port.open({ baudRate });

    parser.reset();
    state.serial.port = port;
    state.serial.closing = false;
    state.mode = 'serial';
    state.paused = false;
    updateConnectionUi();

    const reader = port.readable.getReader();
    state.serial.reader = reader;

    while (!state.serial.closing) {
      const { value, done } = await reader.read();
      if (done) break;
      if (value && !state.paused) {
        parser.feed(value);
      }
    }
    reader.releaseLock();
  } catch (err) {
    if (err?.name !== 'NotFoundError') {
      console.error('Web Serial error:', err);
      alert(`Serial error: ${err.message || err}`);
    }
  } finally {
    await disconnectSerial();
  }
}

function clearAll() {
  state.nextId = 1;
  state.totalFrames = 0;
  state.crcErrors = 0;
  state.fpsTimestamps.length = 0;
  state.packets.length = 0;
  state.pendingRows.length = 0;
  state.faults.length = 0;
  state.subscriptions.length = 0;
  state.nodes.clear();
  for (const key of Object.keys(state.telemetry)) {
    state.telemetry[key] = null;
  }
  renderInspector(null);
  state.dirty.kpis = true;
  state.dirty.nodes = true;
  state.dirty.faults = true;
  state.dirty.subs = true;
  state.dirty.tableRebuild = true;
  scheduleRender();
}

function exportJsonl() {
  if (state.packets.length === 0) return;
  const content = serializeJsonl(state.packets);
  const blob = new Blob([content], { type: 'application/x-ndjson;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `deos-can-capture-${new Date().toISOString().replaceAll(':', '-').slice(0, 19)}.jsonl`;
  a.click();
  URL.revokeObjectURL(url);
}

function stopReplay() {
  if (state.replay.timer) {
    clearTimeout(state.replay.timer);
    state.replay.timer = null;
  }
  els.btnReplayStop.disabled = true;
}

function appendReplayEntries(resetExisting = false) {
  stopReplay();
  if (state.replay.entries.length === 0) return;
  if (resetExisting) clearAll();
  parser.reset();
  for (const entry of state.replay.entries) {
    parser.feed(entry.wireBytes);
  }
  state.dirty.tableRebuild = true;
  scheduleRender();
}

function startReplay(speedMultiplier) {
  stopReplay();
  if (state.replay.entries.length === 0) return;
  clearAll();
  parser.reset();
  state.replay.index = 0;
  els.btnReplayStop.disabled = false;

  const step = () => {
    const { entries, index } = state.replay;
    if (index >= entries.length) {
      stopReplay();
      return;
    }
    const cur = entries[index];
    parser.feed(cur.wireBytes);
    state.replay.index = index + 1;

    if (state.replay.index < entries.length) {
      const next = entries[state.replay.index];
      const rawDelta = Math.max(5, Math.min(1000, (next.tsMs - cur.tsMs) || 25));
      const delay = Math.max(4, Math.round(rawDelta / speedMultiplier));
      state.replay.timer = setTimeout(step, delay);
    } else {
      stopReplay();
    }
  };

  step();
}

async function importLogFile(file) {
  if (!file) return;
  stopReplay();
  if (state.mode === 'demo') {
    simulator.stop();
    state.mode = 'disconnected';
  }
  if (state.mode === 'serial') {
    await disconnectSerial();
  }
  updateConnectionUi();

  const text = await file.text();
  const isCsv = file.name.toLowerCase().endsWith('.csv');

  let jsonlText = text;
  let csvSkipped = 0;
  if (isCsv) {
    // Convert CSV into canonical JSONL first before parsing into logs
    const converted = csvToJsonl(text);
    jsonlText = converted.jsonlText;
    csvSkipped = converted.skipped;
  }

  const parsed = parseJsonlLog(jsonlText);
  const totalSkipped = csvSkipped + parsed.skipped;

  state.replay.entries = parsed.entries;
  state.replay.filename = file.name;
  state.replay.format = isCsv ? 'CSV → JSONL' : 'JSONL';
  state.replay.sessions = parsed.sessions;

  els.replayFormat.textContent = state.replay.format;
  els.replayFilename.textContent = file.name;
  const skipNote = totalSkipped > 0 ? ` (${totalSkipped} skipped)` : '';
  const sessNote = parsed.sessions > 1 ? ` · ${parsed.sessions} sessions` : '';
  els.replayMeta.textContent = `${parsed.entries.length.toLocaleString()} frames${sessNote}${skipNote}`;
  els.replayBar.hidden = false;

  // Append imported frames so existing logs stay preserved (click Clear to reset)
  appendReplayEntries(false);
}

function exportCsv() {
  if (state.packets.length === 0) return;
  const header = 'id,timestamp,priority,source,destination,class,service,command,seq,len,summary,payload_hex\n';
  const rows = state.packets.map((r) => {
    const cols = [
      r.id,
      r.timestamp,
      r.prio.name,
      r.srcName,
      r.dstName,
      r.clsName,
      r.svcName,
      r.cmdName,
      r.msg.sequence,
      r.msg.payloadLen,
      `"${String(r.msg.decoded.summary).replaceAll('"', '""')}"`,
      `"${bytesToHex(r.msg.payload)}"`,
    ];
    return cols.join(',');
  });

  const blob = new Blob([header + rows.join('\n')], { type: 'text/csv;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `deos-can-capture-${new Date().toISOString().replaceAll(':', '-').slice(0, 19)}.csv`;
  a.click();
  URL.revokeObjectURL(url);
}

/* ---------------- Initialization ---------------- */
function populateFilterSelects() {
  for (const [id, name] of Object.entries(NODES)) {
    if (Number(id) === 0) continue;
    const opt = document.createElement('option');
    opt.value = id;
    opt.textContent = `${name} (${hex(Number(id))})`;
    els.filterNode.append(opt);
  }
  for (const [id, name] of Object.entries(SERVICES)) {
    const opt = document.createElement('option');
    opt.value = id;
    opt.textContent = name;
    els.filterService.append(opt);
  }
  for (const [id, name] of Object.entries(CLASSES)) {
    const opt = document.createElement('option');
    opt.value = id;
    opt.textContent = name;
    els.filterClass.append(opt);
  }
}

function bindEvents() {
  els.btnConnect.addEventListener('click', () => {
    if (state.mode === 'serial') disconnectSerial();
    else connectSerial();
  });

  els.btnDemo.addEventListener('click', async () => {
    if (state.mode === 'demo') {
      simulator.stop();
      state.mode = 'disconnected';
      state.paused = false;
      updateConnectionUi();
    } else {
      if (state.mode === 'serial') await disconnectSerial();
      parser.reset();
      state.mode = 'demo';
      state.paused = false;
      simulator.start();
      updateConnectionUi();
    }
  });

  els.btnPause.addEventListener('click', () => {
    state.paused = !state.paused;
    updateConnectionUi();
  });

  els.btnClear.addEventListener('click', () => {
    stopReplay();
    clearAll();
  });
  els.btnExportJsonl.addEventListener('click', exportJsonl);
  els.btnExport.addEventListener('click', exportCsv);

  // Import .jsonl / .csv log file (button + drag-and-drop)
  els.btnImport.addEventListener('click', () => {
    els.fileImport.value = '';
    els.fileImport.click();
  });
  els.fileImport.addEventListener('change', () => {
    const file = els.fileImport.files?.[0];
    if (file) importLogFile(file);
  });
  document.addEventListener('dragover', (evt) => evt.preventDefault());
  document.addEventListener('drop', (evt) => {
    evt.preventDefault();
    const file = evt.dataTransfer?.files?.[0];
    if (file) importLogFile(file);
  });

  els.btnReplayAll.addEventListener('click', () => appendReplayEntries(true));
  els.btnReplay1x.addEventListener('click', () => startReplay(1));
  els.btnReplay5x.addEventListener('click', () => startReplay(5));
  els.btnReplayStop.addEventListener('click', stopReplay);

  els.crcSelect.addEventListener('change', () => {
    parser.crcMode = els.crcSelect.value;
  });

  // Subscriptions & Card Refresh/Sub actions
  els.subService.addEventListener('change', populateSubCommandOptions);
  els.btnSubSend.addEventListener('click', sendSubscribe);
  document.querySelectorAll('.sub-preset').forEach((btn) => {
    btn.addEventListener('click', () => {
      els.subInterval.value = btn.dataset.ms;
    });
  });
  document.querySelectorAll('.card-refresh').forEach((btn) => {
    btn.addEventListener('click', () => pollCardTarget(btn.dataset.sub));
  });
  document.querySelectorAll('.card-sub').forEach((btn) => {
    btn.addEventListener('click', () => toggleCardSubscription(btn.dataset.sub));
  });

  // Faults
  els.faultNodeSelect.addEventListener('change', renderFaults);
  els.btnFaultRefresh.addEventListener('click', () => refreshFaultsForNode());

  // Tabs
  document.querySelectorAll('.tab').forEach((tabBtn) => {
    tabBtn.addEventListener('click', () => switchTab(tabBtn.dataset.view));
  });

  // Sniffer row selection
  els.snifferTbody.addEventListener('click', (evt) => {
    const tr = evt.target.closest('tr');
    if (!tr || !tr.dataset.id) return;
    const id = Number(tr.dataset.id);
    const rec = state.packets.find((p) => p.id === id);
    if (!rec) return;

    els.snifferTbody.querySelectorAll('tr.is-selected').forEach((r) => r.classList.remove('is-selected'));
    tr.classList.add('is-selected');
    renderInspector(rec);
  });

  // Filters
  const onFilterChange = () => {
    state.filters.node = els.filterNode.value;
    state.filters.service = els.filterService.value;
    state.filters.msgClass = els.filterClass.value;
    state.filters.search = els.filterSearch.value.trim();
    state.dirty.tableRebuild = true;
    scheduleRender();
  };
  els.filterNode.addEventListener('change', onFilterChange);
  els.filterService.addEventListener('change', onFilterChange);
  els.filterClass.addEventListener('change', onFilterChange);
  els.filterSearch.addEventListener('input', onFilterChange);

  // Wiring modal (native <dialog> + backdrop click dismiss)
  els.btnWiring.addEventListener('click', () => els.wiringDialog.showModal());
  els.btnCloseWiring.addEventListener('click', () => els.wiringDialog.close());
  els.wiringDialog.addEventListener('click', (evt) => {
    if (evt.target === els.wiringDialog) els.wiringDialog.close();
  });

  // Periodic refresh for FPS decay & node staleness timers
  setInterval(() => {
    if (state.fpsTimestamps.length > 0 || state.nodes.size > 0) {
      state.dirty.kpis = true;
      state.dirty.nodes = true;
      scheduleRender();
    }
  }, 500);
}

// Firmware OTA Engine & UI bindings
const otaLogEl = $('ota-log');
function appendOtaLog(line) {
  if (!otaLogEl) return;
  const ts = formatTime(new Date());
  otaLogEl.textContent += `\n[${ts}] ${line}`;
  otaLogEl.scrollTop = otaLogEl.scrollHeight;
}

const otaEngine = new DeosOtaEngine({
  sendFrame: sendDeosFrame,
  onLog: appendOtaLog,
  onProgress: (written, total, kbps) => {
    const pct = total > 0 ? Math.min(100, (written * 100) / total) : 0;
    const bar = $('ota-progress-bar');
    const txt = $('ota-progress-text');
    const spd = $('ota-speed-text');
    if (bar) bar.style.width = `${pct.toFixed(1)}%`;
    if (txt) txt.textContent = `${written} / ${total} B (${pct.toFixed(1)}%)`;
    if (spd) spd.textContent = `${kbps.toFixed(1)} KB/s`;
  },
  onState: (st) => {
    const badge = $('ota-state-badge');
    if (badge) setBadge(badge, st.stateName, st.stateCode === 5 ? 'danger' : (st.stateCode === 4 ? 'ok' : (st.stateCode > 0 ? 'info' : 'muted')));
    const setTxt = (id, v) => { const n = $(id); if (n) n.textContent = v; };
    setTxt('ota-st-ver', st.version);
    setTxt('ota-st-conf', st.confirmed ? 'YES' : 'NO (TEST)');
    setTxt('ota-st-pend', st.upgradePending ? 'YES' : 'NO');
    setTxt('ota-st-bytes', `${st.bytesWritten} / ${st.expectedSize}`);
    setTxt('ota-st-err', st.errName);
    setTxt('ota-st-owner', st.sessionSrc ? hex(st.sessionSrc) : 'NONE');
  },
});

function otaParams() {
  return {
    target: Number($('ota-target')?.value ?? 17),
    source: Number($('ota-source')?.value ?? 240),
    hwType: Number($('ota-hw-type')?.value ?? 1),
    permanent: Boolean($('ota-permanent')?.checked),
  };
}

function bindOtaControls() {
  const fileInput = $('ota-file');
  fileInput?.addEventListener('change', async () => {
    const file = fileInput.files?.[0];
    if (!file) return;
    try {
      const ab = await file.arrayBuffer();
      const { bytes, format } = await parseFirmwareFile(file.name, ab);
      const header = inspectMcubootHeader(bytes);
      const sha256 = await computeSha256(bytes);
      otaEngine.setFirmware({ bytes, header, sha256, filename: file.name, format });
      const meta = $('ota-file-meta');
      const shaEl = $('ota-sha256');
      if (meta) {
        meta.textContent = `${file.name} | ${format} | ${bytes.length} B | MCUboot Header: ${header.valid ? 'VALID (0x96F3B83D)' : 'MISSING / UNSIGNED'} | ver ${header.version.join('.')}`;
      }
      if (shaEl) shaEl.textContent = `SHA-256: ${bytesToHexCompact(sha256)}`;
    } catch (err) {
      appendOtaLog(`File parse error: ${err.message || err}`);
    }
  });

  const guard = (fn) => async () => {
    try { await fn(otaParams()); } catch (err) { appendOtaLog(`ERROR: ${err.message || err}`); }
  };

  $('btn-ota-mode-svc')?.addEventListener('click', guard(({ source }) => otaEngine.setMode({ source, mode: 2 })));
  $('btn-ota-mode-man')?.addEventListener('click', guard(({ source }) => otaEngine.setMode({ source, mode: 0 })));
  $('btn-ota-status')?.addEventListener('click', guard(({ target, source }) => otaEngine.queryStatus({ target, source })));
  $('btn-ota-begin')?.addEventListener('click', guard(({ target, source, hwType, permanent }) => otaEngine.begin({ target, source, hwType, permanent })));
  $('btn-ota-stream')?.addEventListener('click', guard(({ target, source }) => otaEngine.stream({ target, source })));
  $('btn-ota-pause')?.addEventListener('click', () => otaEngine.pauseStream());
  $('btn-ota-finish')?.addEventListener('click', guard(({ target, source }) => otaEngine.finish({ target, source })));
  $('btn-ota-reboot')?.addEventListener('click', guard(({ target, source }) => otaEngine.reboot({ target, source, delayMs: 300 })));
  $('btn-ota-confirm')?.addEventListener('click', guard(({ target, source }) => otaEngine.confirm({ target, source })));
  $('btn-ota-abort')?.addEventListener('click', guard(({ target, source }) => otaEngine.abort({ target, source })));
  $('btn-ota-auto')?.addEventListener('click', guard(async ({ target, source, hwType, permanent }) => {
    const resB = await otaEngine.begin({ target, source, hwType, permanent });
    if (resB !== 0) return;
    await otaEngine.stream({ target, source });
    if (otaEngine.offset >= (otaEngine.firmware?.length ?? 0)) {
      await otaEngine.finish({ target, source });
    }
  }));
}

// Boot
if (!('serial' in navigator)) {
  els.serialWarn.hidden = false;
}
populateFilterSelects();
populateSubCommandOptions();
renderSubscriptions();
bindEvents();
bindOtaControls();
updateConnectionUi();
