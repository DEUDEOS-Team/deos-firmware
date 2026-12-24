#!/usr/bin/env python3
"""
DEOS Core OTA Bootloader Flasher (DEOS_SERVICE_OTA = 0x0B)

Supports:
  - Transports:
      * udp    : Raspberry Pi Ethernet -> MAIN_STM32 (192.168.1.10:5001) -> any ECU
      * serial : User USB CDC / diagnosis_active_node / LoRa UART ([0xAA][0x55] framing)
  - Firmware inputs:
      * .bin   : MCUboot signed binary (recommended: zephyr.signed.bin)
      * .hex   : Intel HEX (converted to contiguous binary)
      * .elf   : ELF32 little-endian PT_LOAD extractor (raw image; unsigned warning)
  - Modes:
      * --auto : full mode-service -> status -> begin -> stream -> finish -> reboot -> wait -> confirm
      * step   : individual manual commands with NO target session timeout
                 (status, mode-service, mode-manual, begin, stream, finish, reboot, confirm, abort)
"""

import argparse
import hashlib
import os
import socket
import struct
import sys
import time
from pathlib import Path
from typing import Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent.parent
sys.path.insert(0, str(REPO_ROOT / "lib" / "deos_protocol" / "python"))
import deos  # noqa: E402

MCUBOOT_MAGIC = 0x96F3B83D
WIRE_MAGIC = b"\xAA\x55"
FLAG_NONE = 0x00
FLAG_ACK_REQ = 0x01
FLAG_IS_ACK = 0x02

NODE_ALIASES = {
    "main": deos.NODE_MAIN_STM32,
    "main_stm32": deos.NODE_MAIN_STM32,
    "traction": deos.NODE_TRACTION,
    "steering": deos.NODE_STEERING,
    "brake": deos.NODE_BRAKE,
    "bms_gateway": deos.NODE_BMS_GATEWAY,
    "bms_gw": deos.NODE_BMS_GATEWAY,
}

HW_TYPE_ALIASES = {
    "unknown": 0x00,
    "stm32h5": 0x01,
    "stm32f4": 0x02,
    "linux_pc": 0x03,
    "esp32": 0x04,
}


def crc16_ccitt_false(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse_node_id(value: str) -> int:
    key = value.strip().lower()
    if key in NODE_ALIASES:
        return NODE_ALIASES[key]
    return int(value, 0)


def parse_hw_type(value: str) -> int:
    key = value.strip().lower()
    if key in HW_TYPE_ALIASES:
        return HW_TYPE_ALIASES[key]
    return int(value, 0)


def parse_intel_hex(text: str) -> bytes:
    upper = 0
    chunks = {}
    min_addr = None
    max_end = 0

    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise ValueError(f"Invalid Intel HEX line {lineno}: missing ':'")
        record = bytes.fromhex(line[1:])
        if len(record) < 5:
            raise ValueError(f"Invalid Intel HEX line {lineno}: too short")
        length = record[0]
        addr = (record[1] << 8) | record[2]
        rtype = record[3]
        data = record[4:4 + length]
        if (sum(record) & 0xFF) != 0:
            raise ValueError(f"Invalid Intel HEX checksum on line {lineno}")
        if rtype == 0x00:
            full_addr = upper + addr
            chunks[full_addr] = data
            min_addr = full_addr if min_addr is None else min(min_addr, full_addr)
            max_end = max(max_end, full_addr + length)
        elif rtype == 0x01:
            break
        elif rtype == 0x02:
            upper = struct.unpack(">H", data)[0] << 4
        elif rtype == 0x04:
            upper = struct.unpack(">H", data)[0] << 16

    if min_addr is None:
        raise ValueError("Intel HEX contains no data records")

    out = bytearray([0xFF] * (max_end - min_addr))
    for addr, data in chunks.items():
        off = addr - min_addr
        out[off:off + len(data)] = data
    return bytes(out)


def parse_elf32(raw: bytes) -> bytes:
    if len(raw) < 52 or raw[:4] != b"\x7fELF":
        raise ValueError("Not a valid ELF binary")
    if raw[4] != 1 or raw[5] != 1:
        raise ValueError("Only ELF32 little-endian firmware files are supported")

    e_phoff = struct.unpack_from("<I", raw, 28)[0]
    e_phentsize = struct.unpack_from("<H", raw, 42)[0]
    e_phnum = struct.unpack_from("<H", raw, 44)[0]

    segs = []
    min_addr = None
    max_end = 0
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, _flags, _align = struct.unpack_from(
            "<IIIIIIII", raw, off
        )
        if p_type != 1 or p_filesz == 0:  # PT_LOAD
            continue
        load_addr = p_paddr if p_paddr != 0 else p_vaddr
        seg_data = raw[p_offset:p_offset + p_filesz]
        segs.append((load_addr, seg_data))
        min_addr = load_addr if min_addr is None else min(min_addr, load_addr)
        max_end = max(max_end, load_addr + p_filesz)

    if min_addr is None:
        raise ValueError("ELF contains no loadable PT_LOAD segments")

    out = bytearray([0xFF] * (max_end - min_addr))
    for addr, data in segs:
        out[addr - min_addr:addr - min_addr + len(data)] = data
    return bytes(out)


def load_firmware_file(path: Path) -> bytes:
    ext = path.suffix.lower()
    raw = path.read_bytes()
    if ext == ".hex":
        return parse_intel_hex(raw.decode("utf-8"))
    if ext == ".elf":
        return parse_elf32(raw)
    return raw


def inspect_mcuboot_header(image: bytes) -> Tuple[bool, Tuple[int, int, int], int]:
    if len(image) < 32:
        return False, (0, 0, 0), 0
    magic, _load_addr, hdr_size, _prot_tlv, img_size, _flags = struct.unpack_from("<IIHHII", image, 0)
    maj, min_, rev, _build = struct.unpack_from("<BBHI", image, 20)
    return (magic == MCUBOOT_MAGIC), (maj, min_, rev), (hdr_size + img_size)


class UdpTransport:
    def __init__(self, host: str, port: int, bind_port: int = 0):
        self.remote = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", bind_port))
        self.sock.settimeout(0.5)

    def send(self, uf_bytes: bytes) -> None:
        self.sock.sendto(uf_bytes, self.remote)

    def recv(self, timeout_s: float) -> Optional[bytes]:
        self.sock.settimeout(timeout_s)
        try:
            data, _addr = self.sock.recvfrom(256)
            return data
        except socket.timeout:
            return None

    def close(self) -> None:
        self.sock.close()


class SerialTransport:
    def __init__(self, port: str, baudrate: int):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pyserial is required for --transport serial") from exc
        self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.05)
        self.rx_buf = bytearray()

    def send(self, uf_bytes: bytes) -> None:
        body = bytes([FLAG_ACK_REQ, len(uf_bytes)]) + uf_bytes
        crc = crc16_ccitt_false(body)
        wire = WIRE_MAGIC + body + struct.pack("<H", crc)
        self.ser.write(wire)
        self.ser.flush()

    def recv(self, timeout_s: float) -> Optional[bytes]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            chunk = self.ser.read(256)
            if chunk:
                self.rx_buf.extend(chunk)
            frame = self._pop_frame()
            if frame is not None:
                return frame
        return None

    def _pop_frame(self) -> Optional[bytes]:
        while len(self.rx_buf) >= 6:
            idx = self.rx_buf.find(WIRE_MAGIC)
            if idx < 0:
                self.rx_buf.clear()
                return None
            if idx > 0:
                del self.rx_buf[:idx]
            if len(self.rx_buf) < 4:
                return None
            flag = self.rx_buf[2]
            length = self.rx_buf[3]
            total = 4 + length + 2
            if length > 128:
                del self.rx_buf[:2]
                continue
            if len(self.rx_buf) < total:
                return None
            pkt = bytes(self.rx_buf[:total])
            del self.rx_buf[:total]
            rx_crc = struct.unpack_from("<H", pkt, 4 + length)[0]
            if crc16_ccitt_false(pkt[2:4 + length]) != rx_crc:
                continue
            if flag == FLAG_IS_ACK:
                continue
            return pkt[4:4 + length]
        return None

    def close(self) -> None:
        self.ser.close()


class DeosOtaClient:
    def __init__(self, transport, source_id: int, target_id: int, timeout_s: float = 1.5):
        self.transport = transport
        self.source_id = source_id
        self.target_id = target_id
        self.timeout_s = timeout_s
        self.seq = 0

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def request(self, msg_class: int, service: int, command: int,
                payload: bytes = b"", dst: Optional[int] = None,
                retries: int = 3, timeout_s: Optional[float] = None) -> Tuple[int, bytes]:
        target = self.target_id if dst is None else dst
        eff_timeout = self.timeout_s if timeout_s is None else timeout_s
        last_err = None

        for attempt in range(retries):
            msg = deos.DeosMessage(
                destination=target,
                source=self.source_id,
                priority=deos.PRIO_SERVICE,
                message_class=msg_class,
                service=service,
                command=command,
                sequence=self._next_seq(),
                payload=payload,
            )
            self.transport.send(msg.encode())
            deadline = time.monotonic() + eff_timeout
            while time.monotonic() < deadline:
                remain = max(0.05, deadline - time.monotonic())
                raw = self.transport.recv(remain)
                if raw is None:
                    break
                rx = deos.DeosMessage.decode(raw)
                if rx is None:
                    continue
                if (rx.message_class == deos.CLASS_RESPONSE and
                        rx.service == service and
                        rx.command == command and
                        rx.source == target and
                        rx.destination == self.source_id and
                        len(rx.payload) >= 1):
                    return rx.payload[0], rx.payload[1:]
            last_err = TimeoutError(
                f"No RESPONSE for svc=0x{service:02X} cmd=0x{command:02X} from 0x{target:02X} "
                f"(attempt {attempt + 1}/{retries})"
            )
        raise last_err

    def set_mode(self, mode: int) -> int:
        res, _ = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_SYSTEM, deos.CMD_SYSTEM_MODE,
            bytes([mode]), dst=deos.NODE_MAIN_STM32,
        )
        return res

    def get_status(self) -> Tuple[int, dict]:
        res, body = self.request(
            deos.CLASS_REQUEST, deos.SERVICE_OTA, deos.CMD_OTA_STATUS, b"",
        )
        if res != deos.RESULT_SUCCESS or len(body) < 16:
            return res, {}
        ota_state, last_err, flags, hw_type, written, expected, maj, mn, pat, owner = struct.unpack_from(
            "<BBBBIIBBBB", body, 0
        )
        return res, {
            "state": ota_state,
            "last_error": last_err,
            "confirmed": bool(flags & deos.DEOS_OTA_STATUS_FLAG_CONFIRMED),
            "upgrade_pending": bool(flags & deos.DEOS_OTA_STATUS_FLAG_UPGRADE_PENDING),
            "enabled": bool(flags & deos.DEOS_OTA_STATUS_FLAG_ENABLED),
            "hw_type": hw_type,
            "bytes_written": written,
            "expected_size": expected,
            "version": f"{maj}.{mn}.{pat}",
            "session_src": owner,
        }

    def begin(self, image_size: int, hw_type: int, version: Tuple[int, int, int],
              permanent: bool = False) -> Tuple[int, dict]:
        flags = deos.DEOS_OTA_BEGIN_FLAG_PERMANENT if permanent else 0
        pl = struct.pack(
            "<IBBBBBBH",
            image_size, self.target_id, hw_type,
            version[0], version[1], version[2],
            flags, 0,
        )
        res, body = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_BEGIN, pl,
            timeout_s=5.0,
        )
        if res != deos.RESULT_SUCCESS or len(body) < 11:
            return res, {}
        max_chunk, win, resume_off, slot_cap = struct.unpack_from("<HBII", body, 0)
        return res, {
            "max_chunk": max_chunk,
            "window": win,
            "resume_offset": resume_off,
            "slot_capacity": slot_cap,
        }

    def send_chunk(self, offset: int, data: bytes, retries: int = 5) -> Tuple[int, int]:
        off_bytes = struct.pack("<I", offset)
        crc = crc16_ccitt_false(off_bytes + data)
        pl = off_bytes + struct.pack("<H", crc) + data
        res, body = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_DATA, pl,
            retries=retries, timeout_s=2.0,
        )
        next_off = struct.unpack_from("<I", body, 0)[0] if len(body) >= 4 else offset
        return res, next_off

    def stream_image(self, image: bytes, max_chunk: int = 52, start_offset: int = 0) -> None:
        total = len(image)
        offset = start_offset
        t0 = time.monotonic()
        last_print = 0.0

        while offset < total:
            chunk = image[offset:offset + max_chunk]
            res, next_off = self.send_chunk(offset, chunk)
            if res == deos.RESULT_SUCCESS:
                offset = next_off
            elif res == deos.RESULT_OUT_OF_RANGE:
                offset = next_off
            else:
                raise RuntimeError(f"OTA_DATA failed at offset {offset}: result={res}")

            now = time.monotonic()
            if (now - last_print) >= 0.2 or offset >= total:
                elapsed = max(0.001, now - t0)
                kbps = (offset - start_offset) / 1024.0 / elapsed
                pct = (offset * 100.0) / total
                print(f"\rStreaming: {offset}/{total} B ({pct:5.1f}%)  {kbps:5.1f} KB/s", end="", flush=True)
                last_print = now
        print()

    def finish(self, sha256_digest: bytes) -> Tuple[int, int]:
        res, body = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_FINISH, sha256_digest,
            timeout_s=10.0,
        )
        written = struct.unpack_from("<I", body, 0)[0] if len(body) >= 4 else 0
        return res, written

    def reboot(self, delay_ms: int = 300) -> int:
        res, _ = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_REBOOT,
            struct.pack("<H", delay_ms),
        )
        return res

    def confirm(self) -> Tuple[int, bool]:
        res, body = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_CONFIRM, b"",
        )
        confirmed = bool(body[0]) if len(body) >= 1 else False
        return res, confirmed

    def abort(self) -> int:
        res, _ = self.request(
            deos.CLASS_COMMAND, deos.SERVICE_OTA, deos.CMD_OTA_ABORT, b"",
        )
        return res


def main() -> int:
    ap = argparse.ArgumentParser(description="DEOS Core OTA Bootloader Flasher (0x0B)")
    ap.add_argument("--transport", choices=("udp", "serial"), default="udp")
    ap.add_argument("--host", default="192.168.1.10")
    ap.add_argument("--port", type=int, default=5001)
    ap.add_argument("--bind-port", type=int, default=0)
    ap.add_argument("--serial-port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--source", type=parse_node_id, default=deos.NODE_ROS_BRIDGE)
    ap.add_argument("--target", type=parse_node_id, required=True)
    ap.add_argument("--hw-type", type=parse_hw_type, default=0x01)
    ap.add_argument("--file", type=Path, help="Firmware file (.signed.bin / .bin / .hex / .elf)")
    ap.add_argument("--allow-unsigned", action="store_true")
    ap.add_argument("--permanent", action="store_true")
    ap.add_argument("--delay-ms", type=int, default=300)
    ap.add_argument("--no-confirm", action="store_true")
    ap.add_argument("--action", choices=(
        "auto", "status", "mode-service", "mode-manual",
        "begin", "stream", "finish", "reboot", "confirm", "abort",
    ), default="auto")
    args = ap.parse_args()

    tr = UdpTransport(args.host, args.port, args.bind_port) if args.transport == "udp" \
        else SerialTransport(args.serial_port, args.baud)
    client = DeosOtaClient(tr, args.source, args.target)

    try:
        if args.action == "status":
            res, st = client.get_status()
            print(f"OTA_STATUS res={res} {st}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "mode-service":
            res = client.set_mode(deos.MODE_SERVICE)
            print(f"MODE(SERVICE) res={res}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "mode-manual":
            res = client.set_mode(deos.MODE_MANUAL)
            print(f"MODE(MANUAL) res={res}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "reboot":
            res = client.reboot(args.delay_ms)
            print(f"OTA_REBOOT res={res}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "confirm":
            res, confirmed = client.confirm()
            print(f"OTA_CONFIRM res={res} confirmed={confirmed}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "abort":
            res = client.abort()
            print(f"OTA_ABORT res={res}")
            return 0 if res == deos.RESULT_SUCCESS else 1

        if not args.file:
            ap.error("--file is required for begin/stream/finish/auto")

        image = load_firmware_file(args.file)
        is_mcuboot, ver, _declared = inspect_mcuboot_header(image)
        digest = hashlib.sha256(image).digest()
        print(f"Image: {args.file} ({len(image)} B) | MCUboot={is_mcuboot} | ver={ver[0]}.{ver[1]}.{ver[2]} | sha256={digest.hex()}")
        if not is_mcuboot and not args.allow_unsigned:
            print("ERROR: Missing MCUboot header magic (0x96F3B83D). Use zephyr.signed.bin or --allow-unsigned.")
            return 2

        if args.action == "begin":
            res, info = client.begin(len(image), args.hw_type, ver, args.permanent)
            print(f"OTA_BEGIN res={res} {info}")
            return 0 if res == deos.RESULT_SUCCESS else 1
        if args.action == "stream":
            res, st = client.get_status()
            start_off = st.get("bytes_written", 0) if res == deos.RESULT_SUCCESS else 0
            client.stream_image(image, deos.OTA_MAX_CHUNK_DATA, start_off)
            return 0
        if args.action == "finish":
            res, written = client.finish(digest)
            print(f"OTA_FINISH res={res} bytes_written={written}")
            return 0 if res == deos.RESULT_SUCCESS else 1

        # AUTO full sequence
        print("[1/6] Switching MAIN_STM32 to DEOS_MODE_SERVICE...")
        res = client.set_mode(deos.MODE_SERVICE)
        if res != deos.RESULT_SUCCESS:
            print(f"ERROR: MODE(SERVICE) rejected (res={res})")
            return 1

        print("[2/6] Querying target OTA_STATUS...")
        res, st = client.get_status()
        if res != deos.RESULT_SUCCESS or not st.get("enabled"):
            print(f"ERROR: Target OTA unavailable (res={res}, status={st})")
            return 1

        print("[3/6] Sending OTA_BEGIN...")
        res, info = client.begin(len(image), args.hw_type, ver, args.permanent)
        if res != deos.RESULT_SUCCESS:
            print(f"ERROR: OTA_BEGIN failed (res={res})")
            return 1

        print("[4/6] Streaming firmware chunks...")
        client.stream_image(image, info.get("max_chunk", deos.OTA_MAX_CHUNK_DATA), info.get("resume_offset", 0))

        print("[5/6] Verifying SHA-256 & MCUboot header (OTA_FINISH)...")
        res, written = client.finish(digest)
        if res != deos.RESULT_SUCCESS:
            print(f"ERROR: OTA_FINISH failed (res={res})")
            return 1
        print(f"Verified {written} bytes in slot1!")

        print(f"[6/6] Rebooting target in {args.delay_ms} ms (OTA_REBOOT)...")
        res = client.reboot(args.delay_ms)
        if res != deos.RESULT_SUCCESS:
            print(f"ERROR: OTA_REBOOT failed (res={res})")
            return 1

        if not args.no_confirm:
            print("Waiting for target to come back online after MCUboot swap...")
            time.sleep(1.5)
            deadline = time.monotonic() + 20.0
            online = False
            while time.monotonic() < deadline:
                try:
                    res, st = client.get_status()
                    if res == deos.RESULT_SUCCESS:
                        print(f"Target online: ver={st['version']} confirmed={st['confirmed']}")
                        online = True
                        break
                except TimeoutError:
                    pass
                time.sleep(0.5)
            if not online:
                print("ERROR: Target did not respond within 20 s after reboot")
                return 1
            res, confirmed = client.confirm()
            print(f"OTA_CONFIRM res={res} confirmed={confirmed}")
            return 0 if (res == deos.RESULT_SUCCESS and confirmed) else 1

        return 0
    finally:
        tr.close()


if __name__ == "__main__":
    raise SystemExit(main())
