#!/usr/bin/env python3
import serial
import struct
import threading
import sys
from datetime import datetime


def tprint(*args, **kwargs):
    msg = " ".join(map(str, args))
    print(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {msg}", **kwargs)


# DEOS Protocol v2.0 (0x20) Constants
DEOS_PROTOCOL_VERSION = 0x20
DEOS_NODE_MAIN_STM32 = 0x01
DEOS_NODE_GROUND_CONTROL = 0x02

DEOS_PRIO_CONTROL = 2

DEOS_CLASS_COMMAND = 0x01
DEOS_CLASS_EVENT = 0x02
DEOS_CLASS_REQUEST = 0x04
DEOS_CLASS_RESPONSE = 0x05

DEOS_SERVICE_DIAGNOSTIC = 0x01

DEOS_CMD_DIAG_DTC = 0x01
DEOS_CMD_DIAG_CLEAR_DTCS = 0x02

DEOS_RESULT_SUCCESS = 0x00

RESULT_NAMES = {
    0: "SUCCESS",
    1: "UNSUPPORTED",
    2: "INVALID_PARAMETER",
    3: "OUT_OF_RANGE",
    4: "NOT_ALLOWED",
    5: "BUSY",
    6: "NOT_READY",
    7: "INTERNAL_ERROR",
}

DTC_SEVERITY = {
    1: "INFO",
    2: "WARNING",
    3: "ERROR",
    4: "CRITICAL",
}

DTC_STATE = {
    0: "INACTIVE",
    1: "ACTIVE",
    2: "LATCHED",
}

DTC_NAMES = {
    0: "END_OF_LIST",
    1: "INTERNAL_SOFTWARE_ERROR",
    2: "WATCHDOG_RESET",
    3: "INVALID_CONFIGURATION",
    4: "COMMUNICATION_TIMEOUT",
    5: "LOCAL_STORAGE_ERROR",
    6: "ESTOP_TRIGGERED",
    7: "MEMORY_ALLOCATION_FAILED",
    8: "WATCHDOG_INIT_FAILED",
    9: "ESTOP_HARDWARE_FAULT",
    10: "AUTONOMY_TIMEOUT",
    11: "STATE_TRANSITION_REJECTED",
}

LORA_MAGIC_1 = 0xAA
LORA_MAGIC_2 = 0x55
LORA_FLAG_NONE = 0x00


def crc16_ccitt(crc, data):
    for byte in data:
        crc ^= (byte << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc <<= 1
        crc &= 0xFFFF
    return crc


class DeosDtcViewer:
    def __init__(self, port="/dev/ttyUSB0", baudrate=115200):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            tprint(f"Baudrate {baudrate} ile {port} portuna baglanildi.")
        except Exception as e:
            tprint(f"Seri port hatasi: {e}")
            sys.exit(1)

        self.seq = 0
        self.running = True

    def send_lora_frame(self, flag, payload_bytes):
        length = len(payload_bytes)
        crc = crc16_ccitt(0xFFFF, struct.pack("<B", flag))
        crc = crc16_ccitt(crc, struct.pack("<B", length))
        if length > 0:
            crc = crc16_ccitt(crc, payload_bytes)

        header = struct.pack("<BBBB", LORA_MAGIC_1, LORA_MAGIC_2, flag, length)
        footer = struct.pack("<H", crc)
        self.ser.write(header + payload_bytes + footer)
        self.ser.flush()

    def request_dtcs(self, dest_node):
        header = struct.pack(
            "<BBBBBBBBB",
            dest_node, DEOS_NODE_GROUND_CONTROL, DEOS_PRIO_CONTROL, DEOS_PROTOCOL_VERSION,
            DEOS_CLASS_REQUEST, DEOS_SERVICE_DIAGNOSTIC, DEOS_CMD_DIAG_DTC,
            self.seq, 0,
        )
        self.seq = (self.seq + 1) & 0xFF
        self.send_lora_frame(LORA_FLAG_NONE, header)

    def clear_dtcs(self, dest_node, dtc_id=None):
        payload = b"" if dtc_id is None else struct.pack("<H", dtc_id)
        header = struct.pack(
            "<BBBBBBBBB",
            dest_node, DEOS_NODE_GROUND_CONTROL, DEOS_PRIO_CONTROL, DEOS_PROTOCOL_VERSION,
            DEOS_CLASS_COMMAND, DEOS_SERVICE_DIAGNOSTIC, DEOS_CMD_DIAG_CLEAR_DTCS,
            self.seq, len(payload),
        )
        self.seq = (self.seq + 1) & 0xFF
        self.send_lora_frame(LORA_FLAG_NONE, header + payload)

    def rx_thread(self):
        state = 0
        rx_flag = 0
        rx_len = 0
        rx_buf = bytearray()

        while self.running:
            try:
                c = self.ser.read(1)
            except Exception:
                break
            if not c:
                continue
            b = c[0]

            if state == 0:
                if b == LORA_MAGIC_1:
                    state = 1
            elif state == 1:
                if b == LORA_MAGIC_2:
                    state = 2
                elif b != LORA_MAGIC_1:
                    state = 0
            elif state == 2:
                rx_flag = b
                state = 3
            elif state == 3:
                rx_len = b
                rx_buf = bytearray()
                if rx_len > 100:
                    state = 0
                elif rx_len == 0:
                    state = 5
                else:
                    state = 4
            elif state == 4:
                rx_buf.append(b)
                if len(rx_buf) >= rx_len:
                    state = 5
            elif state == 5:
                crc_lo = b
                state = 6
            elif state == 6:
                rx_crc = crc_lo | (b << 8)
                calc = crc16_ccitt(0xFFFF, struct.pack("<B", rx_flag))
                calc = crc16_ccitt(calc, struct.pack("<B", rx_len))
                if rx_len > 0:
                    calc = crc16_ccitt(calc, bytes(rx_buf))
                if calc == rx_crc:
                    self.handle_packet(rx_flag, bytes(rx_buf))
                state = 0

    def handle_packet(self, flag, payload):
        if len(payload) < 9:
            return
        dest, src, prio, ver, msg_class, service, cmd, seq, payload_len = struct.unpack(
            "<BBBBBBBBB", payload[:9]
        )
        msg_payload = payload[9 : 9 + payload_len]

        if service != DEOS_SERVICE_DIAGNOSTIC:
            return

        if cmd == DEOS_CMD_DIAG_CLEAR_DTCS and msg_class == DEOS_CLASS_RESPONSE and len(msg_payload) >= 1:
            tprint(f"[DTC CLEAR RESP] Node 0x{src:02X} -> {RESULT_NAMES.get(msg_payload[0], msg_payload[0])}")
            return

        if cmd != DEOS_CMD_DIAG_DTC:
            return

        tag = "DTC RESP" if msg_class == DEOS_CLASS_RESPONSE else "DTC EVENT"
        if msg_class == DEOS_CLASS_RESPONSE:
            if len(msg_payload) < 1:
                return
            res = msg_payload[0]
            if res != DEOS_RESULT_SUCCESS:
                tprint(f"[{tag}] Node 0x{src:02X} -> ERR={RESULT_NAMES.get(res, res)}")
                return
            if len(msg_payload) < 11:
                return
            rec = msg_payload[1:11]
        elif msg_class == DEOS_CLASS_EVENT and len(msg_payload) >= 10:
            rec = msg_payload[:10]
        else:
            return

        dtc_id, severity, d_state, count, time_ms = struct.unpack("<HBBHI", rec)
        if dtc_id == 0x0000:
            tprint(f"[{tag}] --- Liste Sonu (Node 0x{src:02X}) ---")
        else:
            name = DTC_NAMES.get(dtc_id, f"DTC(0x{dtc_id:04X})")
            sev_str = DTC_SEVERITY.get(severity, f"UNK({severity})")
            state_str = DTC_STATE.get(d_state, f"UNK({d_state})")
            tprint(
                f"[{tag}] Node 0x{src:02X} -> {name} (0x{dtc_id:04X}) | "
                f"Sev: {sev_str} | Durum: {state_str} | Kez: {count} | Son MS: {time_ms}"
            )

    def run(self):
        threading.Thread(target=self.rx_thread, daemon=True).start()
        tprint("--- DEOS DTC Viewer (v2.0) Baslatildi ---")
        tprint("Komutlar: 'd' (listele), 'c' (tumunu sil), 'c 0x0004' (tekil sil), 'q' (cik)")

        try:
            while True:
                line = input().strip()
                if line.lower() == "q":
                    break
                if line.lower() == "d":
                    tprint("[TX] MAIN_STM32 (0x01) -> DTC listesi isteniyor...")
                    self.request_dtcs(DEOS_NODE_MAIN_STM32)
                elif line.lower() == "c":
                    tprint("[TX] MAIN_STM32 (0x01) -> Tum DTC'ler temizleniyor...")
                    self.clear_dtcs(DEOS_NODE_MAIN_STM32)
                elif line.lower().startswith("c "):
                    try:
                        dtc_id = int(line.split()[1], 0)
                        tprint(f"[TX] MAIN_STM32 (0x01) -> DTC 0x{dtc_id:04X} siliniyor...")
                        self.clear_dtcs(DEOS_NODE_MAIN_STM32, dtc_id)
                    except ValueError:
                        tprint("Gecersiz ID. Ornek: c 0x0004")
                else:
                    tprint("Komutlar: d | c | c 0xXXXX | q")
        except KeyboardInterrupt:
            pass

        self.running = False
        self.ser.close()


if __name__ == "__main__":
    DeosDtcViewer(port="/dev/ttyUSB0", baudrate=115200).run()
