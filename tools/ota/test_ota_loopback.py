#!/usr/bin/env python3
"""Loopback mock-ECU test for tools/ota/deos_ota_flash.py (UDP + CRC retry + idempotence + SHA-256)."""

import hashlib
import socket
import struct
import sys
import threading
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
sys.path.insert(0, str(SCRIPT_DIR.parent.parent / "lib" / "deos_protocol" / "python"))

import deos  # noqa: E402
import deos_ota_flash as ota  # noqa: E402


def make_fake_mcuboot_image(body_len: int = 1234, ver=(2, 1, 0)) -> bytes:
    hdr = struct.pack("<IIHHIIBBHII", ota.MCUBOOT_MAGIC, 0, 32, 0, body_len, 0,
                      ver[0], ver[1], ver[2], 0, 0)
    body = bytes([(i * 37 + 13) & 0xFF for i in range(body_len)])
    return hdr + body


class MockOtaEcu:
    def __init__(self, node_id: int = deos.NODE_STEERING):
        self.node_id = node_id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.port = self.sock.getsockname()[1]
        self.sock.settimeout(0.1)
        self.running = True
        self.mode = deos.MODE_MANUAL
        self.state = deos.DEOS_OTA_STATE_IDLE
        self.buf = bytearray()
        self.expected = 0
        self.confirmed = True
        self.inject_bad_crc_once = True
        self.inject_dup_drop_once = True
        self.version = (2, 0, 0)
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.sock.close()

    def _reply(self, addr, req: deos.DeosMessage, res: int, extra: bytes = b""):
        resp = deos.DeosMessage(
            destination=req.source,
            source=req.destination,
            priority=deos.PRIO_SERVICE,
            message_class=deos.CLASS_RESPONSE,
            service=req.service,
            command=req.command,
            sequence=req.sequence,
            payload=bytes([res]) + extra,
        )
        self.sock.sendto(resp.encode(), addr)

    def _loop(self):
        while self.running:
            try:
                raw, addr = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            msg = deos.DeosMessage.decode(raw)
            if not msg:
                continue
            if msg.service == deos.SERVICE_SYSTEM and msg.command == deos.CMD_SYSTEM_MODE:
                self.mode = msg.payload[0]
                self._reply(addr, msg, deos.RESULT_SUCCESS, bytes([self.mode]))
                continue
            if msg.service != deos.SERVICE_OTA:
                continue
            if msg.command == deos.CMD_OTA_STATUS:
                flags = deos.DEOS_OTA_STATUS_FLAG_ENABLED
                if self.confirmed:
                    flags |= deos.DEOS_OTA_STATUS_FLAG_CONFIRMED
                pl = struct.pack(
                    "<BBBBIIBBBB",
                    self.state, 0, flags, 0x01, len(self.buf), self.expected,
                    self.version[0], self.version[1], self.version[2], 0,
                )
                self._reply(addr, msg, deos.RESULT_SUCCESS, pl)
            elif msg.command == deos.CMD_OTA_BEGIN:
                assert self.mode == deos.MODE_SERVICE
                img_size, target_id, hw_type, maj, mn, pat, _fl, _rsv = struct.unpack_from("<IBBBBBBH", msg.payload, 0)
                assert target_id == self.node_id and hw_type == 0x01
                self.expected = img_size
                self.pending_ver = (maj, mn, pat)
                self.buf.clear()
                self.state = deos.DEOS_OTA_STATE_RECEIVING
                self._reply(addr, msg, deos.RESULT_SUCCESS, struct.pack("<HBII", 52, 1, 0, 983040))
            elif msg.command == deos.CMD_OTA_DATA:
                off = struct.unpack_from("<I", msg.payload, 0)[0]
                rx_crc = struct.unpack_from("<H", msg.payload, 4)[0]
                data = msg.payload[6:]
                calc_crc = ota.crc16_ccitt_false(msg.payload[:4] + data)
                assert rx_crc == calc_crc
                if self.inject_bad_crc_once and off == 52:
                    self.inject_bad_crc_once = False
                    self._reply(addr, msg, deos.RESULT_OUT_OF_RANGE, struct.pack("<I", len(self.buf)))
                    continue
                if off < len(self.buf):
                    self._reply(addr, msg, deos.RESULT_SUCCESS, struct.pack("<I", len(self.buf)))
                    continue
                assert off == len(self.buf)
                self.buf.extend(data)
                if self.inject_dup_drop_once and off == 104:
                    self.inject_dup_drop_once = False
                    continue  # drop ACK to test client retry + ECU idempotence
                self._reply(addr, msg, deos.RESULT_SUCCESS, struct.pack("<I", len(self.buf)))
            elif msg.command == deos.CMD_OTA_FINISH:
                digest = hashlib.sha256(self.buf).digest()
                assert digest == msg.payload
                self.state = deos.DEOS_OTA_STATE_READY_TO_REBOOT
                self._reply(addr, msg, deos.RESULT_SUCCESS, struct.pack("<I", len(self.buf)))
            elif msg.command == deos.CMD_OTA_REBOOT:
                assert self.state == deos.DEOS_OTA_STATE_READY_TO_REBOOT
                self.state = deos.DEOS_OTA_STATE_IDLE
                self.confirmed = False
                self.version = self.pending_ver
                self._reply(addr, msg, deos.RESULT_SUCCESS)
            elif msg.command == deos.CMD_OTA_CONFIRM:
                self.confirmed = True
                self._reply(addr, msg, deos.RESULT_SUCCESS, b"\x01")


def main():
    ecu = MockOtaEcu()
    ecu.start()
    try:
        img = make_fake_mcuboot_image()
        digest = hashlib.sha256(img).digest()
        is_mcu, ver, _ = ota.inspect_mcuboot_header(img)
        assert is_mcu and ver == (2, 1, 0)

        tr = ota.UdpTransport("127.0.0.1", ecu.port)
        cli = ota.DeosOtaClient(tr, deos.NODE_ROS_BRIDGE, deos.NODE_STEERING, timeout_s=0.3)
        assert cli.set_mode(deos.MODE_SERVICE) == deos.RESULT_SUCCESS
        res, st = cli.get_status()
        assert res == deos.RESULT_SUCCESS and st["enabled"] and st["confirmed"]
        res, info = cli.begin(len(img), 0x01, ver)
        assert res == deos.RESULT_SUCCESS and info["max_chunk"] == 52
        cli.stream_image(img, info["max_chunk"])
        res, written = cli.finish(digest)
        assert res == deos.RESULT_SUCCESS and written == len(img)
        assert cli.reboot(100) == deos.RESULT_SUCCESS
        res, st = cli.get_status()
        assert res == deos.RESULT_SUCCESS and not st["confirmed"] and st["version"] == "2.1.0"
        res, conf = cli.confirm()
        assert res == deos.RESULT_SUCCESS and conf is True
        tr.close()
        print("OTA LOOPBACK TEST PASSED")
    finally:
        ecu.stop()


if __name__ == "__main__":
    main()
