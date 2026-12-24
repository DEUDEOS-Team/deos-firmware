# DEOS Firmware AI Context

```yaml
context_schema: 1
purpose: canonical-first-pass-context-for-code-agents
repository: DEUDEOS-Team/deos-firmware
snapshot:
  firmware: 134602d
  docs: b0fe9220d61dd81c64b48c1a029691fc792a9437
  deos_core: a243e8131a8f1a5b4cdfe470dd56220baf24b9a0
  deos_protocol: de8a75382243f50888d784d634d3e62a025d3cad
  deos_transport_can: 587fc0650a5db989654913385c95415109c8b621
confidence_rule: source-code-overrides-this-file
```

## AGENT_BOOT_SEQUENCE

1. Read `AGENTS.md`.
2. Read this file completely before broad repository searches.
3. Select the task domain from `TARGETED_READ_MAP`; read only the listed source files plus files directly affected by the task.
4. If this file conflicts with code, code is authoritative. Correct this file in the same change.
5. Never infer wire values, payload layouts, routing, or node ownership from memory. Use the canonical source paths below.
6. A task is incomplete when it changes a fact represented here without updating this file.

Do not rescan the entire repository unless this file is missing, internally inconsistent, or the task explicitly requires a repository-wide audit.

## AUTHORITY_AND_BOUNDARIES

Priority, highest first:

1. `AGENTS.md`: permissions and mandatory workflow.
2. Compile-time definitions and implementations in the checked-out source.
3. This file: fast operational model and lookup index.
4. `docs/DEOS_ARCHITECTURE_KNOWLEDGE.md`: routing/LoRa history and design intent.
5. Other READMEs, reports, PDFs, and archived ICD material: explanatory; may lag code.

Mutation boundary:

- Agents may modify application code under `apps/` and repository-level support files when the task requires it.
- Everything under `lib/` is a Git submodule and read-only to agents without Emir Arkalı's explicit approval. This includes `deos_core`, `deos_protocol`, and `deos_transport_can`.
- `docs/` is also a Git submodule. Prefer updating this root context for cross-repository operational facts. Modify the docs submodule only when explicitly requested or authorized.
- A required core/library change must follow the issue workflow in `AGENTS.md`; do not patch the submodule directly.

## REPOSITORY_MODEL

```text
apps/                       independently built Zephyr applications
  common/                   shared C/C++ vehicle headers (include/vehicle/safety_config.h, include/vehicle/topology.h) and NEW_NODE_GUIDE.md
  main_node/                central router/gateway, state authority, lighting, IMU, LoRa, Ethernet, CAN
  traction/                 CAN-FD traction endpoint, current active endpoint example
  bms_gateway/              CAN-FD hosted-node gateway for BMS_MAIN and BMS_AUX
  steering/                 CAN-FD steering endpoint (ZYT52 QDEC encoder + Hall zero-recalibration)
  brake/                    placeholder directory; no buildable application at snapshot
  brake_can_test/           standalone Classic CAN (500 kbps) brake linear-actuator bench test app
  diagnosis_control_node/   bidirectional CAN-FD <-> User USB CDC ACM diagnostic bridge node
  diagnosis_active_node/    active DIAG_TOOL (0xF0) CAN-FD bridge + SD logger + on-command fault sweep
  dummy_can/                Classic CAN (500 kbps) bench controller targeting apps/brake_can_test (NUCLEO-H563ZI PD0/PD1)
  dummy_uart/               UART/frame test application
  lora_transmitter/         standalone LoRa transport test application
  simple_uart_listener/     standalone UART listener
lib/                        read-only submodules
  deos_core/                Zephyr runtime: dispatch, router, subscriptions, faults, node contexts
  deos_protocol/            portable C99 message/frame/codec/registry layer
  deos_transport_can/       Zephyr asynchronous CAN-FD transport and 29-bit CAN codec
tools/can_diagnostics_web/  browser-based Web Serial CAN-FD diagnostic dashboard and sniffer
tools/lora_test_suite/      GROUND_CONTROL-side Python protocol/test tools
tools/lora_config/          Ebyte radio configuration only
docs/                       separate documentation submodule
tests/desktop/              host-side tests/build artifacts
west.yml                    Zephyr revision/workspace manifest
```

Applications currently compile library `.c` files explicitly in their `CMakeLists.txt`; do not assume automatic module linkage. Preserve system includes such as `<deos/deos.h>` and `<deos/deos_can.h>`.

## PROTOCOL_CONSTANTS

Canonical lookup paths:

- IDs/enums/version/timing: `lib/deos_protocol/include/deos/deos_icd.h`
- message and payload structs: `lib/deos_protocol/include/deos/deos_types.h`
- public runtime API: `lib/deos_core/include/deos/deos.h`
- universal frame: `lib/deos_protocol/include/deos/deos_frame.h`
- DTC (Diagnostic Trouble Code) IDs/API: `lib/deos_core/include/deos/deos_dtc.h` (global `deos_dtc_id_t` in `deos_icd.h`)
- calibration engine API: `lib/deos_core/include/deos/deos_cal.h`
- centralized state machine API: `lib/deos_core/include/deos/deos_state.h`
- optional NVS + CRC32 storage API: `lib/deos_core/include/deos/deos_storage.h`
- CAN API: `lib/deos_transport_can/include/deos/deos_can.h`

Stable snapshot facts:

```yaml
protocol_version: 0x20
max_payload_bytes: 60
universal_frame:
  header_bytes: 9
  layout: [destination, source, priority, version, class, service, command, sequence, payload_length, payload]
can_fd:
  arbitration_bitrate: 500000
  data_bitrate: 2000000
  id_bits:
    priority: 28..26
    class: 25..22
    service: 21..16
    destination: 15..8
    source: 7..0
```

Never serialize C enums or unpacked structs by assuming host ABI size. Wire payloads must use the packed ICD payload structs or explicit fixed-width bytes/little-endian codec helpers. State payloads are one byte.

### NODE_REGISTRY

| ID | Symbol | Runtime ownership / route |
|---:|---|---|
| `0x00` | `DEOS_NODE_INVALID` | Invalid / unassigned |
| `0x01` | `DEOS_NODE_MAIN_STM32` | `apps/main_node`; local on router (state authority, lighting, router) |
| `0x02` | `DEOS_NODE_GROUND_CONTROL` | Python/ground station over UART LoRa |
| `0x03` | `DEOS_NODE_ROS_BRIDGE` | Ethernet Connected-UDP (`192.168.1.20:5001`) ROS 2 bridge |
| `0x10` | `DEOS_NODE_TRACTION` | `apps/traction`; CAN-FD |
| `0x11` | `DEOS_NODE_STEERING` | `apps/steering`; CAN-FD |
| `0x12` | `DEOS_NODE_BRAKE` | intended `apps/brake`; CAN-FD |
| `0x13` | `DEOS_NODE_IMU` | hosted locally by `main_node` (`DEOS_SERVICE_IMU = 0x09`) |
| `0x20` | `DEOS_NODE_BMS_MAIN` | hosted by `bms_gateway`; CAN-FD |
| `0x21` | `DEOS_NODE_BMS_AUX` | hosted by `bms_gateway`; CAN-FD |
| `0x22` | `DEOS_NODE_BMS_GATEWAY` | physical `apps/bms_gateway`; CAN-FD |
| `0xF0` | `DEOS_NODE_DIAG_TOOL` | User USB CDC ACM diagnostic tool on `main_node` (`USB_CDC`) and CAN-FD diagnostic bridges (`apps/diagnosis_control_node`, `apps/diagnosis_active_node`); `Role::OPERATOR` |
| `0xFE` | `DEOS_NODE_CAN_BROADCAST` | local delivery plus CAN-only forwarding |
| `0xFF` | `DEOS_NODE_GLOBAL_BROADCAST` | local delivery plus all registered physical transports except ingress |

### SERVICES_AND_COMMANDS

```yaml
# Platform Services (0x00..0x03) — Pattern A (command IDs disambiguated by Message Class)
SYSTEM_0x00: {STATE: 0x01, MODE: 0x02, NODE_INFO: 0x03, HEARTBEAT: 0x04, PING: 0x05, SUBSCRIBE: 0x06, UNSUBSCRIBE: 0x07}
DIAGNOSTIC_0x01: {DTC: 0x01, CLEAR_DTCS: 0x02, NET_STATS: 0x03} # 0x01: REQ->11B RESP (50ms) & unsolicited 10B EVENT on state/severity change; 0x02: 0B all / 2B single
CALIBRATION_0x02: {STATUS: 0x01, START: 0x02, ABORT: 0x03, SAVE_RESULT: 0x04, CLEAR_RESULT: 0x05}
PARAMETERS_0x03: {READ: 0x01, WRITE: 0x02, SAVE: 0x03, RESTORE_DEFAULTS: 0x04}
# Vehicle Domain Services (0x04..0x0A)
MOTION_0x04: {CMD_VEL: 0x01, LINEAR_VEL: 0x02, ANGULAR_VEL: 0x03, STEERING_ANGLE: 0x04, BRAKE: 0x05} # DEOS_CLASS_SETPOINT (no response)
TRACTION_0x05: {STATUS: 0x01, SET_TORQUE_LIMIT: 0x02}
STEERING_0x06: {STATUS: 0x01}
BRAKE_0x07: {STATUS: 0x01, SET_PARK: 0x02}
BMS_0x08: {STATUS: 0x01, CELL_VOLTAGES: 0x02, TEMPERATURES: 0x03, BALANCING: 0x04} # Batched CAN-FD + 5B bitmask
IMU_0x09: {ALL_DATA: 0x01, ACCEL: 0x02, GYRO: 0x03, MAG: 0x04}
LIGHTING_0x0A: {STATUS: 0x01, SET_LIGHT: 0x02} # DEOS_LIGHT_HAZARD=0x05 included
OTA_0x0B: {STATUS: 0x01, BEGIN: 0x02, DATA: 0x03, FINISH: 0x04, REBOOT: 0x05, CONFIRM: 0x06, ABORT: 0x07} # Unicast-only, primary MCU only, no session timeout, MCUboot dual-bank + ECDSA-P256
```

Message classes (6 zero-exception classes, CAN-priority ordered): `SETPOINT=0`, `COMMAND=1`, `EVENT=2`, `STATUS=3`, `REQUEST=4`, `RESPONSE=5`. Priorities: `EMERGENCY=0`, `CRITICAL_CONTROL=1`, `CONTROL=2`, `STATUS=3`, `SERVICE=4`, `NETWORK=5`, `LOW=6`, `BACKGROUND=7`. State values: `INIT=0`, `STANDBY=1`, `READY=2`, `ACTIVE=3`, `CALIBRATING=4`, `SAFE=5`, `FAULT=6`, `UNKNOWN=0xFF`. Modes: `MANUAL=0` (boot default), `AUTONOMOUS=1`, `SERVICE=2`, `TEST=3`, `UNKNOWN=0xFF`.

## CORE_RUNTIME_MODEL

Initialization order for an endpoint:

```text
deos_init(config)
-> optional deos_register_local_node(...) before start
-> deos_set_node_info[_for_node](...)
-> deos_register_telemetry_handler[_for_node](...) / deos_register_command_handler[_for_node](...) / deos_register_handler[_for_node](...)
-> transport init (CAN: deos_can_transport_init)
-> deos_start()
```

Rules:

- `deos_init` registers the primary local node and initializes DTCs (`deos_dtc.c`: default `DEOS_MAX_DTC_RECORDS=32`, priority-ordered eviction when full + guaranteed `CRITICAL` escalation, no severity downgrade while `ACTIVE`/`LATCHED`, 5 s console log throttling, thread-local re-entrancy guard, self-fault TX suppression, 300 ms post-`deos_start()` boot-pending flush, unsolicited 10 B `DEOS_CLASS_EVENT / DEOS_CMD_DIAG_DTC (0x01)` push on create / state change / severity escalation with severity-mapped priority [`CRITICAL=EMERGENCY`, `ERROR=STATUS`, `WARNING=LOW`, `INFO=BACKGROUND`] to `DEOS_VEHICLE_DTC_EVENT_TARGETS` from `apps/common/include/vehicle/topology.h`, standard v2.0 11 B `[0x00, 10 B]` `RESPONSE` dump @ 50 ms pacing, and `CLEAR_DTCS (0x02)` supporting both 0 B clear-all and 2 B single `dtc_id` LE), dispatch, router, per-transport atomic network stats (`DEOS_CMD_DIAG_NET_STATS (0x03)` auto-handled in `deos_dispatch_local` / `deos_network.c`, returning 30 B `deos_diag_net_stats_resp_payload` for a single registered `transport_id`, `DEOS_RESULT_UNSUPPORTED` for an unregistered physical transport, or a 20 ms-paced list of registered physical transports + `0xFF` sentinel when queried with 0 B / `0xFF`), subscriptions (periodic AND automatic FNV-1a 32-bit hash-based `ON_CHANGE (period_ms = 0xFFFF)` sampled every 50 ms on any telemetry handler without extra application notify code), and optional OTA bootloader engine (`deos_ota.c`, `CONFIG_DEOS_OTA=y`: built-in `DEOS_SERVICE_OTA = 0x0B` backed by Zephyr MCUboot `SWAP_USING_MOVE` + `flash_img` on dedicated `deos_ota_wq`, zero session inactivity timeout, chunk CRC-16 + flash read-back SHA-256 + ECDSA-P256, `STANDBY`/`SAFE`/`FAULT` + `DEOS_MODE_SERVICE` gate; both `OPERATOR` and `ROS_BRIDGE` may enter `SERVICE` mode).
- Compile-time response enforcement: register `REQUEST`/subscribable telemetry with `deos_register_telemetry_handler[_for_node](svc, cmd, fn, ctx)` (callback fills raw payload and returns `deos_result_t`; core automatically sends `RESPONSE [res, payload]` on `REQUEST` and raw `STATUS` on subscription/ON_CHANGE), register discrete `COMMAND` handlers with `deos_register_command_handler[_for_node](svc, cmd, fn, ctx)` (core automatically sends `RESPONSE [res, optional_body]` on unicast and stays silent on broadcast), and use `deos_register_handler[_for_node](svc, cmd, fn)` for fire-and-forget `SETPOINT`/`STATUS`/`EVENT`/`RESPONSE` handlers.
- Hosted nodes require `hosted_nodes_enabled=true`; register them before `deos_start`.
- `deos_send` sends as the primary node. `deos_send_from_node` requires the source to be a registered local node.
- `deos_send_response` addresses the original source and prepends a one-byte `deos_result_t` to optional response data; `deos_send_telemetry` dispatches raw `STATUS` during subscription callbacks or `RESPONSE` on direct `REQUEST`.
- Handler identity is `(local node, message class, service, command)` in Pattern A; `deos_dispatch.c` routes `REQUEST` to registered telemetry handlers and `COMMAND` to registered command handlers.
- Transport RX decodes and calls `deos_feed_message` or `deos_feed_frame` with the actual ingress transport.
- Transport TX callbacks registered with the router must be nonblocking. Queue with `K_NO_WAIT`; physical I/O belongs in a dedicated worker thread. Queue-full is a drop plus fault, never a caller stall.
- Core uses static allocation. Do not introduce heap allocation in real-time paths.

## ROUTING_MODEL

`main_node` is the only current router. Its policy in `apps/main_node/src/transport/TransportManager.cpp` maps:

```yaml
MAIN_STM32, IMU: LOCAL
GLOBAL_BROADCAST: BROADCAST_ALL
CAN_BROADCAST: CAN_FD
GROUND_CONTROL: UART_LORA
ROS_BRIDGE: ETH_ROS_BRIDGE
DIAG_TOOL: USB_CDC
TRACTION..BMS_GATEWAY: CAN_FD
otherwise: UNKNOWN/drop
```

Invariant: Split Horizon, Re-Broadcast Guard, Router Traffic Mirror & Router Ingress ACL. A received packet is not forwarded back to its ingress transport. `deos_router` tracks per-thread external dispatch context (`deos_router_get_current_incoming_transport()` / `deos_router_in_external_broadcast_dispatch()`) and automatically blocks synchronous same-`(service, command)` `GLOBAL_BROADCAST` re-broadcast echoes emitted by local handlers during an active external `GLOBAL_BROADCAST` (`DEOS_FAULT_ROUTER_LOOPBACK_DETECTED` WARNING), while never blocking distinct `DEOS_PRIO_EMERGENCY` escalations. `TransportManager` enables `deos_router_set_mirror_transport(DEOS_TRANSPORT_USB_CDC)` so every routed message passing through `main_node` (local, unicast, CAN/global broadcast, and overheard CAN-to-CAN traffic) that did not originate from `USB_CDC` and was not already sent to it receives exactly one best-effort non-blocking mirrored copy over User USB CDC ACM without ever raising emergency TX faults when unplugged. For every non-`LOCAL` message, `deos_router` first invokes the optional `deos_router_set_ingress_filter()` hook (`AccessPolicy::check_ingress` in `apps/main_node/src/network/AccessPolicy.cpp`): Layer 1 enforces strict source-to-transport binding (anti-spoofing: `ROS_BRIDGE` only on `ETH_ROS_BRIDGE`, `GROUND_CONTROL` only on `UART_LORA`, on-vehicle CAN ECUs excluding local `IMU` plus `DIAG_TOOL (0xF0)` on `CAN_FD`, and physical `USB_CDC` granted a full diagnostic/developer ingress exception for any valid non-broadcast source to route to any destination; never broadcast/invalid sources), and Layer 2 enforces role-based management authorization for non-`USB_CDC` transports (`OPERATOR` = `GROUND_CONTROL`/`DIAG_TOOL`, `AUTONOMY` = `ROS_BRIDGE`, `VEHICLE_ECU` = CAN ECUs; `CLEAR_FAULTS`/`RESET_NODE`/`SET_MODE`/`CALIBRATION` writes/`CONFIG` & parameter writes/`SET_STATE(SAFE)` is restricted to `OPERATOR` plus configured physical E-STOP owner nodes (`DEOS_VEHICLE_ESTOP_OWNERS` in `apps/common/include/vehicle/safety_config.h`, consumed by `AppConfig::kEstopOwnerNodes[]` and `deos_vehicle_register_safe_sources()`, registered in core via `deos_state_allow_safe_source[_for_node]()` and verified in `AccessPolicy::is_message_authorized`); actuator/lighting/motion `COMMAND`s (`TRACTION`/`STEERING`/`BRAKE`/`LIGHTING`/`MOTION`) are forwarded without router blocking — when `DEOS_MODE_MANUAL` is active and `ROS_BRIDGE` sends a `COMMAND`, the router still forwards it while emitting a rate-limited `LOG_WRN` and `DEOS_FAULT_AUTONOMY_CMD_IN_MANUAL (WARNING)`; `GET_MODE` is readable by all valid roles; emergency `SET_STATE(FAULT)` is always permitted from any authenticated node as a fail-safe exception). Broadcasts are delivered to local handlers, then forwarded to registered physical transports except ingress — except externally originated `SET_STATE` broadcasts (`GLOBAL_BROADCAST` / `CAN_BROADCAST`), which are gated by `deos_dispatch_local()` returning `0` (if the primary router node rejects `SET_STATE`, forwarding to other transports is blocked), and externally forwarded unicast `SET_STATE` frames (outside `USB_CDC`) require router source authorization (`deos_state_is_source_allowed`). `LOCAL` is a pseudo-transport used for messages created by `deos_send`; it is not hardware. A locally created global broadcast therefore reaches every registered physical transport. State transitions and emergency broadcasts in `deos_state.c` are serialized under `transition_lock` with `atomic_cas()` so a concurrent transition can never overwrite `SAFE`/`FAULT` or emit out-of-order broadcasts.

Broadcast intent:

- `GLOBAL_BROADCAST (0xFF)`: low-frequency critical system-wide events such as state/SAFE transitions.
- `CAN_BROADCAST (0xFE)`: CAN-only frequent traffic such as unified raw `/cmd_vel` (`DEOS_SERVICE_MOTION / CMD_VEL`) and heartbeat/status, avoiding the 2.4 kbps LoRa air link.

## TRANSPORT_MODEL

### CAN_FD

- Implementation: `lib/deos_transport_can/src/deos_can_transport.c` and `deos_can_codec.c`.
- RX ISR only queues `struct can_frame`; RX worker decodes and feeds core.
- TX API queues `deos_message_t` with `K_NO_WAIT` into dual queues: a dedicated 8-slot `DEOS_PRIO_EMERGENCY` priority queue (drained strictly first by `can_tx_thread`, evicting oldest emergency frame on saturation so latest `SAFE`/`FAULT` wins) and a 16-slot normal FIFO queue; TX worker performs `can_send` with bounded timeout (250 ms emergency, 100 ms normal).
- Router installs promiscuous extended-ID filter. Endpoint queries `deos_get_local_nodes()` and installs unicast extended-ID RX filters for the primary node plus all registered hosted local nodes, alongside `GLOBAL_BROADCAST` and `CAN_BROADCAST` (so `deos_register_local_node()` must be called before `deos_can_transport_init()`).
- `deos_can_transport_init` registers the router callback and currently calls `deos_can_transport_start` itself. Some apps call `deos_can_transport_start` again; this is idempotent and returns success when already started.

### UART_LORA

- Application-owned transport: `apps/main_node/src/transport/uart_lora.cpp`.
- STM32 UART: 115200 baud. Radio air rate: 2.4 kbps.
- Two-phase `ITransport`: `init()` configures UART/GPIO and registers router TX callback; `start()` enables IRQ and spawns named `lora_tx`/`lora_rx` threads.
- RX IRQ drains FIFO in 32-byte chunks into ring buffer, signals `m_rx_sem` once per ISR, and defers overflow (`DEOS_FAULT_LORA_RX_BUFFER_OVERFLOW`) and UART error logging to `rx_thread` via atomics (never logs in ISR).
- TX callback and LoRa ACK responses both enqueue onto `m_tx_q` with `K_NO_WAIT`; `tx_thread` streams complete frames into a 512-byte TX ring buffer drained asynchronously by `uart_irq_tx_enable` / `uart_fifo_fill` (zero busy-wait CPU blockage).
- Outer radio framing uses magic `AA 55`, flags, length, universal DEOS frame, CRC16-CCITT via `crc16_itu_t(0xFFFF, ...)`. Inspect the implementation and Python tools before changing framing.
- `tools/lora_config/` configures Ebyte hardware; it is not the protocol test suite.

### ETHERNET

- Connected-UDP transport class: `apps/main_node/src/transport/EthUdpTransport.hpp/.cpp` (`CONFIG_NET_TCP=n`, `SO_SNDTIMEO=50 ms`, wire format `[len (1B)][universal_frame (9+N)]`).
- ROS Bridge UDP (`eth_ros_tx`/`eth_ros_rx`): routed to `ROS_BRIDGE`, binds port `5001`, connected fixed peer `192.168.1.20:5001`, decodes each frame once via `deos_frame_decode`, reports content-agnostic liveness timestamps to `NodeSupervisor`/`AutonomyLinkMonitor` whenever wire format and Layer-1 anti-spoofing pass (before `deos_feed_message`, so a `READY -> ACTIVE` frame immediately observes fresh liveness; never inspects command/payload contents).
- Registered by `TransportManager::init_all()` before CAN-FD starts, eliminating boot-time router registration races. Preserve nonblocking router callbacks.

### USB_CDC

- Application-owned diagnostic & promiscuous traffic-mirror transport: `apps/main_node/src/transport/UsbCdcTransport.hpp/.cpp` (`CONFIG_USB_DEVICE_STACK_NEXT=y`, `CONFIG_USBD_CDC_ACM_CLASS=y`, devicetree alias `usb-diag-uart = &cdc_acm_uart0` on `zephyr_udc0` PA11/PA12; ST-Link `USART3` remains the Zephyr console).
- Wire format matches `apps/diagnosis_control_node`, `uart_lora.cpp`, and `tools/can_diagnostics_web`: `[0xAA][0x55][Flag (1B)][Length (1B)][UniversalFrame (9+N)][CRC_LO][CRC_HI]` with `crc16_itu_t(0xFFFF, [Flag, Length, Payload...])` (little-endian), replying `Flag=0x02` ACK on `Flag=0x01`.
- Two-phase `ITransport` (`usb_cdc_tx`/`usb_cdc_rx` threads, 32-slot `K_NO_WAIT` TX queue, 2048 B atomic whole-frame TX ring buffer, 1024 B RX ring buffer). Silently drops TX frames when no USB host is connected/draining without stalling the router or raising faults.
- Registered with `deos_router_set_mirror_transport(DEOS_TRANSPORT_USB_CDC)` so a copy of all `main_node` traffic passes over User USB, while host RX feeds `deos_feed_message(&msg, DEOS_TRANSPORT_USB_CDC)` with full routing access to all local and remote targets.

## APPLICATION_SNAPSHOTS

### main_node

```yaml
primary_node: MAIN_STM32_0x01
router: true
hosted_nodes: [IMU_0x13]
transports: [CAN_FD, UART_LORA, ETH_ROS_BRIDGE, USB_CDC]
ethernet_ipv4: 192.168.1.10
state_storage: deos_state (core atomic_t + 7x7 transition matrix + source allowlist)
mode_storage: ModeManager (atomic_t ICD deos_mode_t, default DEOS_MODE_MANUAL=0x00, DEOS_CMD_SYSTEM_MODE telemetry + command handlers)
state_authority: MainApp via deos_state callbacks (Latched SAFE/FAULT, mode-gated arming & ROS_BRIDGE limits)
critical_watchdog_nodes: [BMS_MAIN, BMS_AUX, TRACTION, BRAKE, STEERING]
```

Registered application handlers are owned by their respective subsystems: `ModeManager::register_handlers()` (`src/system/`, implementing `IVehicleModeProvider`) owns `DEOS_CMD_SYSTEM_MODE` (`REQUEST` telemetry readable by any valid node + `COMMAND` strictly `OPERATOR`-only when disarmed/halted in `STANDBY`/`SAFE`/`FAULT`, defaulting to `DEOS_MODE_MANUAL` on boot); `LightingController::register_handlers()` owns `DEOS_SERVICE_LIGHTING (0x0A)` (`DEOS_CMD_LIGHTING_STATUS` telemetry + `DEOS_CMD_LIGHTING_SET_LIGHT` command supporting `DEOS_LIGHT_HAZARD = 0x05` and all states including `CALIBRATING`), while `NodeSupervisor::init()` owns `SYSTEM_HEARTBEAT` (`STATUS`), `SYSTEM_STATE` (`RESPONSE`), and `SYSTEM_SUBSCRIBE` (`RESPONSE`). `DEOS_CMD_SYSTEM_STATE` (`REQUEST`/`COMMAND`) is handled centrally by `deos_state`; core handles `PING` (`REQUEST -> RESPONSE [res, 4B ping_id]`), subscriptions (`SUBSCRIBE`/`UNSUBSCRIBE` + auto FNV-1a `ON_CHANGE`), faults (`FAULTS`/`CLEAR_FAULTS`/`FAULT_EVENT`), `NET_STATS`, calibration commands, and state transitions automatically. `deos_fault_raise(..., DEOS_FAULT_SEVERITY_CRITICAL)` automatically transitions the node to `FAULT` (`SAFE` exclusively for `DEOS_FAULT_ESTOP_TRIGGERED`) and broadcasts `GLOBAL_BROADCAST` once per emergency transition. Physical E-STOP owners should invoke the dedicated `deos_state_trigger_estop()` / `deos_state_release_estop()` / `deos_state_is_estop_active()` (and `_for_node`) APIs rather than manipulating E-STOP faults directly; releasing E-STOP clears the active hold interlock only, leaving the system in latched `SAFE` until an operator sends `SET_STATE(STANDBY)`. `SAFE` is strictly operator/E-STOP controlled; software/communication failures escalate only to `FAULT`. `EstopSwitch` (`src/io/`) prefers dedicated devicetree alias `estop` (with dev-board fallback to `sw0` logging a boot warning, and graceful empty `{0}` compile fallback when neither alias exists on a board without a local button), monitors physical E-STOP via GPIO EXTI interrupt (instant `<1 ms` wake of the main supervisor loop), uses atomic `read_fault_logged_` for thread-safe error deduplication, and behaves fail-safe (`is_triggered() == true`) whenever uninitialized or on GPIO read error (`< 0`). `HardwareWatchdog` (`src/system/`) manages the internal STM32 `IWDG` (500 ms timeout), propagates `init()`/`start()` errors upward, and checks boot `hwinfo` reset cause (`DEOS_FAULT_WATCHDOG_RESET`).

`MainApp`'s own boot transition (`INIT -> STANDBY`) is local-only (not broadcast) so endpoints in `INIT` complete their own hardware self-tests undisturbed. `MainApp` keeps all subsystem instances (`ModeManager`, `NodeSupervisor`, `LightingController`, `EstopCoordinator`, `HardwareWatchdog`, `CalibrationManager`, `TransportManager`) private behind intent-revealing methods (`get_mode()`, `is_estop_triggered()`, `are_all_critical_nodes_ready()`, `is_autonomy_link_alive()`). `EstopCoordinator` (`src/system/`, implementing `IEstopStatus`) unifies local physical `EstopSwitch` (when `AppConfig::kMainHasLocalEstop` is true) and remote physical E-STOP owner ECUs (`AppConfig::kEstopOwnerNodes[]`, compile-time asserted to be in `kCriticalEcuProfiles[]` and authorized via `deos_state_allow_safe_source()`): when a remote E-STOP owner reports `SAFE`, `EcuSession`/`NodeSupervisor` escalate `MAIN_STM32` to `SAFE` (never overriding the owner out of `SAFE`), and `EstopCoordinator::reassert_remote_safe_on_can()` emits a defense-in-depth `CAN_BROADCAST SET_STATE(SAFE)` as `MAIN_STM32` so all CAN ECUs enter `SAFE` immediately. `TransportManager` owns the routing policy and performs two-phase transport startup (registering Ethernet and LoRa TX callbacks before CAN-FD starts, then launching worker threads after `deos_start()`). `NodeSupervisor` (decoupled from `MainApp`, using `deos_state` directly) manages each critical node via an encapsulated `EcuSession` state machine (`DISCOVERING`, `SUBSCRIBING`, `SUBSCRIBED`, `RECOVERING`) under a mutex with lock-free deferred TX: in `STANDBY`, unsubscribed nodes are probed via `GET_STATE` every 500 ms/node (staggered); `SUBSCRIBE(HEARTBEAT)` is requested only once a node reports `STANDBY` (or immediately upon an unsolicited `STANDBY` heartbeat); `SUBSCRIBED` requires an explicit `SUBSCRIBE RESPONSE (DEOS_RESULT_SUCCESS)` ACK. `MainApp::validate_state_transition` rejects `STANDBY -> READY` when in `DEOS_MODE_SERVICE`, when `EstopCoordinator` is active/faulted, when STM32 `IWDG` is inactive (`hw_watchdog_.is_active()`), or when any of the 5 critical CAN ECUs is not `SUBSCRIBED` with fresh heartbeats in `STANDBY` (vehicle hardware arming does not require RPi online yet, allowing the operator to arm `READY` while RPi boots); `READY -> ACTIVE` in `DEOS_MODE_AUTONOMOUS` requires live `ROS_BRIDGE` link (`node_supervisor_.is_autonomy_link_alive()`). If a `SUBSCRIBED` node misses its per-ECU heartbeat deadline, `NodeSupervisor` enters that ECU's `RECOVERING` window with 150 ms `GET_STATE` probes to self-recover (re-subscribing at that ECU's configured interval and multi-hop aligning state if healthy); if recovery fails, it raises `DEOS_FAULT_COMMUNICATION_TIMEOUT (CRITICAL)`, transitioning all nodes to `FAULT` until an operator clears faults and sets `STANDBY`. Per-ECU heartbeat/watchdog/recovery profiles and all tunable operational timings/Ethernet endpoints live centrally in `apps/main_node/src/AppConfig.hpp` (`namespace AppConfig`, single source `kCriticalEcuProfiles[]`: motion actuators `TRACTION`/`BRAKE`/`STEERING` at 200 ms HB / 650 ms WD / 500 ms recovery [1150 ms total]; power nodes `BMS_MAIN`/`BMS_AUX` at 450 ms HB / 1400 ms WD / 600 ms recovery [2000 ms total]). Autonomy (`ROS_BRIDGE`) link supervision is encapsulated in `AutonomyLinkMonitor` (`src/network/`, injected with `const IVehicleModeProvider &`): liveness is refreshed content-agnostically by any wire-valid, anti-spoofed frame on `ETH_ROS_BRIDGE` OR any `SYSTEM_HEARTBEAT` from `ROS_BRIDGE`; in `DEOS_MODE_AUTONOMOUS` + `DEOS_STATE_ACTIVE`, enforces `kAutonomyActiveTimeoutMs = 500 ms` (with clean `READY -> ACTIVE` grace window capped at `kAutonomyReadyTimeoutMs = 1500 ms`), raising `DEOS_FAULT_AUTONOMY_TIMEOUT (CRITICAL)` -> `FAULT` on silence; in `DEOS_MODE_MANUAL` (outside `INIT`/`SAFE`/`FAULT`), raises non-critical `DEOS_FAULT_AUTONOMY_TIMEOUT (ERROR)` if silent >1500 ms without stopping manual driving and marks it `INACTIVE` when RPi returns (never overwriting an active `CRITICAL` fault). Any node reporting `FAULT` also escalates `MAIN_STM32` to `FAULT` (and remote CAN ECU `SET_STATE(FAULT)` transitions also record `DEOS_FAULT_REMOTE_ECU_FAULT_ESCALATION (ERROR)` on `MAIN_STM32`). Exterior lighting shared state (`LightingController`) is mutex-protected with GPIO output dirty-checking. `main_node` builds with `CONFIG_SPEED_OPTIMIZATIONS=y` (`-O2`) and `CONFIG_NET_TCP=n`.

The hosted IMU (`ImuSensor`, decoupled from hardware via `IImuDriver` and backed by `Gy85Driver` over Devicetree alias `imu-i2c` -> `&i2c1` PB8/PB9 at 100 kHz with `CONFIG_I2C_TRANSFER_TIMEOUT_MS=50` — `CONFIG_I2C_STM32_BUS_RECOVERY` intentionally disabled due to upstream Zephyr 4.4 `bus_mutex` self-deadlock — for GY-85 ADXL345 `0x53` + ITG3205 `0x68` + HMC5883L `0x1E` / QMC5883L `0x0D` fallback, with board-overlay interrupt/DRDY aliases `imu-accel-int1` D5/PE11, `imu-gyro-int1` D6/PE9, `imu-mag-drdy` D7/PG12 reserved for future EXTI use; mutex-protected I2C & `active_cal_` with periodic peripheral re-init recovery) loads NVS-persisted static biases, probes/configures GY-85 hardware, transitions `DEOS_NODE_IMU` `INIT -> STANDBY` upon hardware readiness (leaving `DEOS_NODE_IMU` in `INIT` with non-critical `DEOS_FAULT_COMMUNICATION_TIMEOUT (ERROR)` if hardware is absent, auto-recovering to `STANDBY` when reads succeed), registers independent `DEOS_SERVICE_IMU (0x09)` telemetry handlers (`ALL_DATA` 18 B `deos_imu_all_payload`, `ACCEL` 6 B, `GYRO` 6 B, `MAG` 6 B `deos_imu_vec3_payload` — returning scaled, bias-compensated, int16-clamped telemetry or failing without sending zeros on I2C error), and registers `DEOS_CAL_ROUTINE_IMU_STATIC_BIAS` (3-axis gyro motion guard) via `deos_cal`. `CalibrationManager` (decoupled from `MainApp` and GPIO via `const IEstopStatus &`, mutex-protected RX/main state) orchestrates `DEOS_CAL_ROUTINE_ALL_AUTO` under global `DEOS_STATE_CALIBRATING` with local/remote E-STOP abort protection; `MainApp::validate_state_transition` rejects arming/calibration while E-STOP is active.

### traction

```yaml
node: TRACTION_0x10
router: false
transport: CAN_FD
board_reference: nucleo_h563zi
handlers: [MOTION_CMD_VEL (SETPOINT), MOTION_LINEAR_VEL (SETPOINT), TRACTION_SET_TORQUE_LIMIT (COMMAND), TRACTION_STATUS (telemetry), LIGHTING_STATUS (STATUS)]
```

`apps/traction/src/main.c` is the best current C endpoint template. It models state, signed target speed (`int16_t` @ `0.001 m/s`, negative = reverse) & yaw/acceleration inputs via `DEOS_SERVICE_MOTION (0x04)` (`DEOS_CLASS_SETPOINT`), torque limit (`deos_register_command_handler`), simulated signed 10 B telemetry (`deos_traction_status_payload` via `deos_register_telemetry_handler`), broadcast-safe command validation, CAN startup, state LEDs, `CALIBRATING` drive interlock, one-shot `deos_send_heartbeat(DEOS_STATE_STANDBY)` boot announcement after local `INIT -> STANDBY`, and `DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO` with Zephyr NVS persistence (`deos_storage`).

### bms_gateway

```yaml
primary_node: BMS_GATEWAY_0x22
hosted_nodes: [BMS_MAIN_0x20, BMS_AUX_0x21]
router: false
transport: CAN_FD (fdcan1)
external_bus: Daly Classic CAN 29-bit (fdcan2, 250 kbps) — cmds 0x90, 0x92, 0x95, 0x96, 0x98, 0x4D, 0x4F
board_overlays: [nucleo_h563zi, nucleo_h7a3zi_q]
language: C++17
handlers: [BMS_STATUS, BMS_CELL_VOLTAGES, BMS_TEMPERATURES, BMS_BALANCING] # all via deos_register_telemetry_handler_for_node
```

Modular C++17 OOP gateway (`BmsGateway`, `BmsDevice`, `DalyParser`, `HardwareWatchdog`). Uses two-phase startup (`init()` before `deos_start()`, `start()` after `deos_can_transport_init()` + `deos_start()`) and compile-time `deos_register_telemetry_handler_for_node()` with explicit little-endian wire packing (`deos_put_u16_le`/`deos_put_i16_le`/`deos_put_u32_le`) for each hosted BMS (`BMS_MAIN` 20S / `BMS_AUX` 7S). In v2.0, cell voltages (`2 + 2K` B, up to `DEOS_BMS_MAX_BATCH_ITEMS = 28`), temperatures (`2 + 2K` B preserving absolute sensor slots between `first_valid` and `last_valid` with `INT16_MIN` for missing gaps), and balancing (`5 B` `[cell_count, u32 balancing_mask]`) are each returned atomically in a single CAN-FD frame (eliminating the legacy `list_sender_thread`, `list_job_q_`, and v1.2 `pending_*_requester_` members, and enabling native periodic + `ON_CHANGE` subscriptions on all 4 BMS commands). `BmsDevice` guards state under `k_mutex` while deferring all DEOS TX/DTC/state calls outside the lock, enforces a 3 s boot grace period before `DEOS_DTC_GW_*_COMM_LOST`, raises edge-triggered Daly `0x98` DTCs (with automatic re-assertion if `CLEAR_DTCS` clears a still-active physical fault/disconnect, and suppresses `INIT -> STANDBY` promotion while a critical alarm is active), evaluates tiered `DEOS_DTC_BMS_CELL_IMBALANCE` (`>=50 mV` INFO, `>=150 mV` WARNING, `>=300 mV` ERROR, `<40 mV` hysteresis `set_inactive`), checks physical sanity bounds (`1500..5000 mV`, `-40.0..+120.0 °C` -> `DEOS_DTC_BMS_INVALID_MEASUREMENT` WARNING tracked with a 4-bit per-source mask `invalid_meas_mask_` so valid frames never flap an active fault), and registers per-node `on_validate` state guards (`DEOS_DTC_STATE_TRANSITION_REJECTED` INFO) blocking `STANDBY`/`READY`/`ACTIVE` while the backing Daly BMS is offline or in a critical alarm. Dedicated 2048 B threads handle Daly RX and Daly polling; `CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=2048` and non-blocking (`K_NO_WAIT`) on-demand Daly requests protect `can_rx`/`sysworkq` heartbeat timing. Raises `DEOS_DTC_CAN_DEV_NOT_READY` (ERROR), `DEOS_DTC_GW_INVALID_FRAME` (WARNING on `DLC != 8` or parse error), and `DEOS_DTC_GW_PROTOCOL_ERROR` (WARNING on RX queue drops or unknown Daly cmd). Monitors CAN Bus-Off via ISR-safe atomic flags (`DEOS_DTC_GW_FD_BUS_OFF` / `DEOS_DTC_GW_CAN_BUS_OFF`) and arms STM32 IWDG (`500 ms`, gracefully degrades on boards without `watchdog0` alias) before transitioning `BMS_GATEWAY` to `STANDBY` (enforced by a `BMS_GATEWAY` `on_validate` guard on `g_wdt_ready`).

### diagnosis_control_node

```yaml
mode: bidirectional CAN-FD <-> User USB CDC ACM bridge + SPI microSD JSONL logger (active CAN_MODE_FD)
transport: direct Zephyr CAN API + deos_can_codec + non-blocking interrupt-driven USB CDC ACM (ring_buf, no deos_core runtime)
board_overlays: [nucleo_h563zi, nucleo_h7a3zi_q]
bridge_uart: cdc_acm_uart0 on zephyr_udc0 (alias bridge-uart); ST-Link USART3 kept for Zephyr LOG_* console
sd_storage: FATFS over SPI1 (Arduino D10-D13, zephyr,sdhc-spi-slot), appends to /SD:/deos_log.jsonl across reboots and auto-converts /SD:/import.csv -> JSONL on boot
wire_format: "[0xAA][0x55][Flag (1B)][Len (1B)][universal_frame (9+N)][crc_lo][crc_hi] with crc16_itu_t(0xFFFF, [Flag, Len, ...]) (DEOS Linker / LoRa L2 compatible)"
web_ui: tools/can_diagnostics_web/ (Web Serial API dashboard + .jsonl/.csv import, conversion & replay)
```

Captures all 29-bit extended-ID CAN-FD frames via a promiscuous RX filter in `CAN_MODE_FD`, queues frames in ISR (`K_NO_WAIT`), decodes DEOS messages with `deos_can_decode_frame`, re-encodes them with `deos_frame_encode`, and streams CRC-16/CCITT-FALSE (`crc16_itu_t`) framed Universal Frames (`Flag=0x00`) over non-blocking interrupt-driven User USB CDC ACM (`ring_buf`). A dedicated `host_rx` thread parses `[0xAA][0x55][Flag][Len][Payload][crc_lo][crc_hi]` from CDC ACM RX, validates `Len <= DEOS_UNIVERSAL_FRAME_MAX_LEN` and CRC-16 over `[Flag, Len, Payload]`, automatically replies with a `Flag=0x02` L2 ACK (`acked_crc`) when `Flag=0x01`, ignores incoming `Flag=0x02` ACKs, decodes via `deos_frame_decode`, normalizes `DEOS_NODE_GROUND_CONTROL (0x02)` sources to `DEOS_NODE_DIAG_TOOL (0xF0)` for CAN-FD authorization/routing compatibility, encodes via `deos_can_encode_frame`, and transmits on CAN-FD via `can_send`. An optional non-blocking `sd_logger` thread (`src/sd_logger.c`) converts any `/SD:/import.csv` into JSONL on boot (logging imported rows and renaming to `import.csv.done`), writes a `session_start` marker, and appends both `rx` and `tx` DEOS frames as JSONL lines to `/SD:/deos_log.jsonl`.

### diagnosis_active_node

```yaml
node: DIAG_TOOL_0xF0
mode: active CAN-FD diagnostic node + bidirectional CAN-FD <-> User USB CDC ACM bridge + SPI microSD JSONL logger
transport: direct Zephyr CAN API + deos_can_codec + USB CDC ACM (ring_buf, no deos_core runtime)
board_overlays: [nucleo_h563zi, nucleo_h7a3zi_q]
active_subscriptions: "none (host/UI-driven; node only forwards host SUBSCRIBE requests)"
fault_queries: "On-command DIAGNOSTIC (0x01) / DTC (0x01): host broadcast (0xFE/0xFF/0xF0) fans out staggered (150 ms) unicast requests to all 8 vehicle nodes; unicast requests forward directly as DIAG_TOOL (0xF0)"
```

Active copy of `apps/diagnosis_control_node` that preserves all bidirectional CAN-FD <-> User USB CDC ACM bridging (DEOS Linker / LoRa L2 framing, automatic `Flag=0x02` ACK on `Flag=0x01`, and `GROUND_CONTROL (0x02)` -> `DIAG_TOOL (0xF0)` source normalization on CAN-FD) and SPI microSD JSONL logging while acting on the CAN-FD bus as `DEOS_NODE_DIAG_TOOL (0xF0)`. Does not initiate any automatic subscriptions on boot (subscriptions are opened solely by the host/UI). DTC querying is strictly on-command: when the host sends a `REQUEST` / `DIAGNOSTIC (0x01)` / `DTC (0x01)` frame addressed to `CAN_BROADCAST (0xFE)`, `GLOBAL_BROADCAST (0xFF)`, or `DIAG_TOOL (0xF0)`, the node fans out staggered (150 ms) unicast `DTC` requests across all 8 queryable vehicle nodes (`MAIN_STM32`, `TRACTION`, `STEERING`, `BRAKE`, `IMU`, `BMS_MAIN`, `BMS_AUX`, `BMS_GATEWAY`); unicast `DTC` frames are sent directly to the target node as `DIAG_TOOL (0xF0)`. Outbound frames are mirrored to USB/SD, and `SUBSCRIBE` ACKs, decoded DTC names (`deos_dtc_name` / `deos_dtc_state_name`) / `END_OF_LIST` (11 B `[res, 10 B]` `RESPONSE` and 10 B raw `EVENT`), and `IMU` (`ALL_DATA`/`ACCEL`/`GYRO`/`MAG`) telemetry are logged to the ST-Link console in addition to streaming all frames over USB.

### steering

```yaml
node: STEERING_0x11
router: false
transport: CAN_FD
language: C++17
board_overlays: [nucleo_h563zi]
hal_interfaces: src/hal/{IEncoderDriver,IHallSensor,IMotorDriver,IStatusIndicator,ICanTransport,IWatchdog}.hpp
hal_stm32: src/hal/stm32/{Stm32QdecEncoder,Stm32HallSensor,Zyt52MotorDriver,NucleoStatusLeds,Stm32CanTransport,Stm32Watchdog}.cpp
domain: src/domain/{SteeringTypes.hpp,SteeringPositionEstimator.cpp,SteeringController.cpp}
app: src/app/{SteeringParamStore.cpp,SteeringApp.cpp} + src/main.cpp (composition root)
sensors: TIM1 QDEC (PE9/PE11, ZYT52 encoder) + Hall zero GPIO with EXTI rising-edge latch (PE14)
watchdog: STM32 IWDG (500 ms) + hwinfo boot reset-cause fault reporting
calibration: DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER (RAM-only debounced/stationary Hall homing, DRY_RUN-safe; mechanical + PID/safety params in NVS key 0x0220 schema v2 with v1 migration)
handlers: [MOTION_CMD_VEL (SETPOINT), MOTION_ANGULAR_VEL (SETPOINT), MOTION_STEERING_ANGLE (SETPOINT), STEERING_STATUS (telemetry), PARAM_READ (telemetry), PARAM_WRITE/SAVE/RESTORE_DEFAULTS (command)]
```

Modular C++17 SOLID architecture isolating all Devicetree/Zephyr hardware bindings inside `src/hal/stm32/` behind narrow interfaces in `src/hal/`; `src/main.cpp` statically wires concrete drivers into hardware-independent `SteeringPositionEstimator`, `SteeringController`, `SteeringParamStore`, and `SteeringApp`. `Stm32CanTransport` uses Zephyr 4.4 `can_set_state_change_callback()` for live Bus-Off state tracking (`is_bus_off()`) plus manual recovery (`try_recover()` under `CONFIG_CAN_MANUAL_RECOVERY_MODE`), and raises `DEOS_DTC_CAN_DEV_NOT_READY` (ERROR) if the CAN device is unavailable. Every 10 ms `SteeringApp::run()` feeds STM32 `IWDG` (`Stm32Watchdog`, 500 ms), polls the mutex-protected encoder/Hall estimator (with EXTI rising-edge latching so sub-10 ms Hall passes are never missed), and drives `SteeringController::control_tick()` (simple ±20% deadband bench-test placeholder awaiting custom control law, software endstop clamping, strict `DEOS_STATE_ACTIVE` + `homed` actuation interlock, bounded `ACTIVE` command-timeout watchdog [`50..5000 ms`, default `500 ms`], and latching overcurrent cutoff). `handle_motion_cmd_vel()` and `handle_motion_angular_vel()` feed a draft reverse-aware `compute_draft_target_angle_cdeg()` (`kDraftWheelbaseM = 1.50`, `kDraftMinSpeedMps = 0.50`, `wz` inverted when `vx < 0`, `TODO(kinematics)`) into `controller_.set_target()`, and rejected `SETPOINT` frames stop the motor silently without raising `DEOS_DTC_STATE_TRANSITION_REJECTED`. Escalates `CRITICAL` DTCs (`-> DEOS_STATE_FAULT` + `GLOBAL_BROADCAST`) on CAN Bus-Off (cleared via `set_inactive` on recovery), `ACTIVE` command timeout, overcurrent, active-state runtime sensor read failure, and unconfigured arming attempts; blocks `READY`/`ACTIVE` transitions until both mechanical configuration and center homing (`is_homed()`) are complete, raises `DEOS_DTC_STATE_TRANSITION_REJECTED` (`WARNING`) only on rejected state transitions (cleared via `set_inactive` on valid non-`FAULT` transitions), uses `deos_dtc_set_inactive()` (not `clear`) on `CAL_UNCALIBRATED` and param-store recovery, and cuts motor output immediately on every non-`ACTIVE` state. Uses `deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING)` from `vehicle/safety_config.h` and holds the node in `DEOS_STATE_INIT` until encoder, Hall, motor driver, IWDG, and GCS mechanical constants (`encoder_cpr`, `gearbox_ratio`, `ratio_weight`) are all valid (preventing `main_node` arming while unconfigured, and auto-promoting `INIT -> STANDBY` + boot heartbeat as soon as GCS configures valid parameters). `SteeringParamStore` raises `DEOS_DTC_LOCAL_STORAGE_ERROR` when `deos_storage_init() != 0`, enforces broadcast guards (including `PARAM_WRITE`) and `OPERATOR`-only ACL on CAN-FD parameter writes, rejects hardware CPR mismatches in `SET_PARAMETER`, validates exact payload sizes and safe parameter ranges, and offloads NVS Flash writes/deletes (`0x0220`, schema v2 persisting mechanical + PID/endstop/current/timeout config with schema v1 backward migration) to `k_work` so `can_rx` never blocks; incremental `zero_offset_counts` remains strictly session-local in RAM. Once initially homed via `STEERING_ZERO_CENTER`, runtime rising Hall passes within ±10.00 deg (`kZeroToleranceCdeg = 1000`) recalibrate RAM zero drift and synchronize `deos_cal` `valid_mask`.

### incomplete_or_test_apps

- `brake`: placeholder at snapshot.
- `dummy_can`: standalone Classic CAN (500 kbps, SP 87.5%, FDCAN1 PD0/PD1 matching `main_node`) bench controller for `apps/brake_can_test` (50 ms periodic `0x00831203` commands, `0x0C830012` status RX, `0x01C01203`/`0x01C00312` PING/PONG, console keys `0/1/2/3/e/r/p/x` + `sw0` button toggle; does not link `deos_core`).
- UART/LoRa sample apps: physical/framing experiments, not replacements for `main_node` transport.

## NEW_NODE_RECIPE

For a new CAN endpoint under `apps/<node>` (see also human checklist in `apps/common/NEW_NODE_GUIDE.md`):

1. Select an existing node/service/command/fault ID from `lib/deos_protocol/include/deos/deos_icd.h`. If absent, a library/ICD change is required; stop and follow the core issue/approval rule.
2. Copy C endpoint structure from `apps/traction` or modular C++17 OOP structure from `apps/main_node`, never from dummy apps.
3. Create `CMakeLists.txt` (merging `app.overlay` + `boards/${BOARD}.overlay`, adding `../common/include` and the 3 `lib/*/include` directories, plus `-fno-threadsafe-statics` for C++), `prj.conf`, `app.overlay` (`chosen { zephyr,can-primary = &fdcan1; }; bitrate=<500000>; bitrate-data=<2000000>;`), board overlay, and sources.
4. Include `<deos/deos.h>`, `<deos/deos_can.h>`, `<deos/deos_state.h>`, `<vehicle/safety_config.h>`, `<vehicle/topology.h>`, and Zephyr `<zephyr/logging/log.h>`. Never `printf`.
5. Configure `deos_config` with the exact node ID (`router_enabled=false`, `hosted_nodes_enabled` as needed) and initialize hardware/IWDG before `deos_init`.
6. Register any hosted nodes (`deos_register_local_node`) **before** `deos_can_transport_init()` and `deos_start()` so CAN-FD hardware RX filters are installed for every local node.
7. **Mandatory `NODE_INFO` (`SYSTEM=0x00`, `REQUEST=0x04`, `Cmd=0x03`, unicast 0 B -> 20 B `deos_node_info_payload` `RESPONSE=0x05`)**: every primary, hosted, and external node must handle it; on `deos_core` nodes, explicitly call `deos_set_node_info[_for_node]()` with accurate `hw_type`, firmware version, `git_hash`, and `supported_services` bitmask (do not leave defaults).
8. Configure state authorization and event topology from the vehicle SSOT via `deos_vehicle_configure_endpoint_state_sources(<node>)` (or `deos_vehicle_configure_all_endpoint_state_sources()` for multi-node boards) plus `deos_vehicle_configure_topology()` — never hand-roll partial allowlists omitting `GROUND_CONTROL`/`DIAG_TOOL` (causes `SAFE -> STANDBY` deadlock if the node hosts E-STOP).
9. Register `deos_state_set_callbacks()`: cut actuator outputs immediately on `SAFE`/`FAULT`/`STANDBY`/`CALIBRATING`, and enforce actuation state gating + command-timeout watchdog in `ACTIVE`.
10. If the node hosts a physical E-STOP button, add it to `DEOS_VEHICLE_ESTOP_OWNERS` in `apps/common/include/vehicle/safety_config.h`, use fail-safe GPIO reading (`< 0 -> triggered`), and call `deos_state_trigger_estop()` / `deos_state_release_estop()` (never auto-exit latched `SAFE` on release). All software/hardware errors escalate to `FAULT` (never `SAFE`).
11. Register all service handlers before `deos_start()`. Validate every incoming `payload_len` before reading; use packed ICD structs and explicit little-endian codec helpers. Keep callbacks short and nonblocking (offload slow I/O or paced lists to queues / `k_work_delayable`; never call `deos_send*` while holding a lock).
12. Initialize CAN transport (`deos_can_transport_init` + Bus-Off callback), call `deos_start()`, start IWDG, complete local hardware self-test, then transition `INIT -> STANDBY` and emit a one-shot boot heartbeat (`deos_send_heartbeat(DEOS_STATE_STANDBY)`).
13. Build independently (`west build -b <board> apps/<node> -d build/<node> --pristine`), verify 0 warnings and `git diff --check`, and update `REPOSITORY_MODEL`, `APPLICATION_SNAPSHOTS`, and `snapshot` hashes in this file.

## CONCURRENCY_AND_SAFETY

- ISR work: capture/queue/signal only. No parsing, logging floods, sleeps, socket I/O, or blocking device calls in ISR.
- Router TX callback: enqueue only; use `K_NO_WAIT`.
- Mutable data shared by main/RX/TX threads must use Zephyr atomics, mutexes, message queues, or ownership transfer.
- Apply local safety effects before network publication. A failed transport must not prevent SAFE state, braking, or local fault indication.
- Avoid lock acquisition followed by `deos_send` when local broadcast dispatch can reenter the same handler and lock.
- Bound all I/O waits. Queue saturation must be observable through logs/faults.
- LoRa bandwidth is scarce; never route periodic CAN telemetry globally without explicit design intent.

## BUILD_AND_VALIDATION

Never run an ambiguous root build. Use:

```bash
west build -b <board> apps/<app> -d build/<app> --pristine
west flash -d build/<app>
```

```bash
# OTA-enabled MCUboot dual-bank build (main_node, traction, steering, bms_gateway)
west build --sysbuild -b nucleo_h563zi apps/<app> -d build/<app> --pristine
west flash -d build/<app>   # First-time ST-Link install (MCUboot + signed app)
# OTA image output: build/<app>/<app>/zephyr/zephyr.signed.bin
```

For `apps/main_node`, optional Kconfig overlays are available for vehicle release (`CONFIG_ASSERT=n`, WRN/ERR logging, `CONFIG_RESET_ON_FATAL_ERROR=y`) and runtime stack/CPU profiling (`CONFIG_THREAD_ANALYZER=y`, 10 s console reports):

```bash
west build -b nucleo_h563zi apps/main_node -d build/main_node_release --pristine -- -DOVERLAY_CONFIG=prj_release.conf
west build -b nucleo_h563zi apps/main_node -d build/main_node_profile --pristine -- -DOVERLAY_CONFIG=prj_profile.conf
```

Known board overlays include `nucleo_h563zi` and, for several apps, `nucleo_h7a3zi_q`. Use the board actually represented by the target app's `boards/<board>.overlay`.

Project helper equivalents when run from the intended app directory:

```bash
zephyrproject -clean
zephyrproject -clean-flash
zephyrproject -flash-only
```

Validation minimum:

- `git diff --check`
- explicit app build for every changed buildable application
- protocol/routing/LoRa changes: targeted Python tool or hardware test when available
- no unrelated submodule pointer changes

## TARGETED_READ_MAP

| Task | Read after this file |
|---|---|
| New endpoint/node | `apps/traction/src/main.c`, its CMake/config/overlays, public `deos.h`, `deos_types.h`, exact ICD enum/payload |
| Main router/state | `apps/common/include/vehicle/safety_config.h`, `apps/common/include/vehicle/topology.h`, `apps/main_node/src/MainApp.cpp/.hpp`, `AppConfig.hpp`, `EstopCoordinator.*`, `NodeSupervisor.*`, `AccessPolicy.*`, `deos_router.c`, `deos_dispatch.c`, `deos_state.c`, `deos_dtc.c` |
| CAN behavior | `deos_can.h`, `deos_can_transport.c`, `deos_can_codec.c`, target app overlay |
| LoRa/UART | `docs/DEOS_ARCHITECTURE_KNOWLEDGE.md`, `uart_lora.cpp/.hpp`, matching Python test/framing code |
| Ethernet | `apps/main_node/src/transport/EthUdpTransport.*`, `TransportManager.*`, routing policy, network config |
| BMS | `apps/bms_gateway/src/*`, BMS payload structs/commands, relevant ICD document only if code is ambiguous |
| DTCs | `deos_dtc.h`, public DTC API, call sites in target app |
| Pub/sub/heartbeat | public subscription APIs, `deos_subscription.c`, `deos_network.c`, target handlers |
| Wire format | `deos_types.h`, `deos_icd.h`, `deos_frame.h/.c`, transport codec; compare portable `deos_protocol` mirror |
| Build/board | app `CMakeLists.txt`, `prj.conf`, `app.overlay`, exact board overlay, `west.yml` |

## CONTEXT_MAINTENANCE_PROTOCOL

Update this file in the same commit when any represented fact changes.

| Code change | Mandatory context update |
|---|---|
| Node ID/owner/hosted-node change | `NODE_REGISTRY`, `APPLICATION_SNAPSHOTS`, snapshot hashes |
| Service/command/state/class value | `SERVICES_AND_COMMANDS` or constants, snapshot hashes |
| Payload/frame/CAN layout | `PROTOCOL_CONSTANTS`, canonical paths if moved, snapshot hashes |
| Route or broadcast behavior | `ROUTING_MODEL`, application snapshot, targeted read map if needed |
| Transport framing/threading/queue behavior | relevant `TRANSPORT_MODEL` and concurrency rule |
| App added/removed/completed | `REPOSITORY_MODEL`, `APPLICATION_SNAPSHOTS`, `NEW_NODE_RECIPE` if pattern changes |
| Public core API/lifecycle | `CORE_RUNTIME_MODEL`, recipe, targeted read map |
| Build board/tooling/config | `BUILD_AND_VALIDATION`, app snapshot |
| Safety/concurrency invariant | `CONCURRENCY_AND_SAFETY` and affected snapshot |
| Submodule pointer update | matching `snapshot` commit and every affected fact |

Maintenance procedure:

1. Edit facts, not history. Remove obsolete statements instead of appending a changelog.
2. Keep identifiers, numeric values, paths, and ownership explicit.
3. Refresh `snapshot` with `git rev-parse HEAD` and `git -C <submodule> rev-parse HEAD`. For a commit that edits this file, `firmware` may temporarily name the verified pre-change base; update it on the next context-affecting change rather than inventing a future hash.
4. Run targeted consistency searches for the changed identifiers.
5. If uncertainty remains, mark it `UNKNOWN` with the exact source needing verification; do not guess.

## KNOWN_LIMITS_AT_SNAPSHOT

- Several applications duplicate explicit library source lists in CMake; adding a core source may require synchronized app CMake updates.
- `steering` and `brake` are not production-complete endpoint references.
- Documentation and portable protocol headers can lag the runtime submodule. Verify duplicate ICD/type definitions before cross-platform wire changes.
- Router dispatch invokes registered TX callbacks sequentially; correctness depends on the nonblocking queue-only callback contract.
- Hardware behavior cannot be proven by compilation alone; CAN, LoRa, Ethernet, GPIO, and timing changes require target validation.
