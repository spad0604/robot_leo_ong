"""Binary UART framing shared with the ESP32 PiTask firmware."""

from dataclasses import dataclass


SOF = 0xAA
MAX_PAYLOAD = 96  # 8 SESS_LIST entries require 1 + 8 * 11 = 89 bytes.

PI_TYPE_AI_RESULT = 0x01
PI_TYPE_LED_SET = 0x02
PI_TYPE_HEARTBEAT = 0x03
PI_TYPE_SESS_INFO = 0x04
PI_TYPE_SESS_DEL_OK = 0x05
PI_TYPE_SESS_LIST = 0x06

PI_CMD_SNAP_REQ = 0x10
PI_CMD_NEW_SESS_REQ = 0x11
PI_CMD_DEL_SESS_REQ = 0x12
PI_CMD_GET_SESS_REQ = 0x13
PI_CMD_POSE_UPDATE = 0x14


def crc8(data: bytes) -> int:
    """CRC-8/ATM, polynomial 0x07, initial value 0."""
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_frame(packet_type: int, payload: bytes = b"") -> bytes:
    if not 0 <= packet_type <= 0xFF:
        raise ValueError("packet_type must fit in one byte")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too large: {len(payload)} > {MAX_PAYLOAD}")
    checked = bytes([packet_type]) + payload
    return bytes([SOF, len(payload), packet_type]) + payload + bytes([crc8(checked)])


@dataclass(frozen=True)
class Frame:
    packet_type: int
    payload: bytes


class FrameParser:
    """Incremental parser that tolerates split reads and leading noise."""

    def __init__(self, max_payload: int = MAX_PAYLOAD):
        self.max_payload = max_payload
        self.buffer = bytearray()
        self.crc_errors = 0
        self.invalid_lengths = 0

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer.extend(data)
        frames = []

        while True:
            try:
                sof_index = self.buffer.index(SOF)
            except ValueError:
                self.buffer.clear()
                break
            if sof_index:
                del self.buffer[:sof_index]
            if len(self.buffer) < 2:
                break

            payload_len = self.buffer[1]
            if payload_len > self.max_payload:
                self.invalid_lengths += 1
                del self.buffer[0]
                continue

            frame_len = payload_len + 4
            if len(self.buffer) < frame_len:
                break

            packet_type = self.buffer[2]
            payload = bytes(self.buffer[3 : 3 + payload_len])
            received_crc = self.buffer[3 + payload_len]
            if received_crc == crc8(bytes(self.buffer[2 : 3 + payload_len])):
                frames.append(Frame(packet_type, payload))
                del self.buffer[:frame_len]
            else:
                self.crc_errors += 1
                # Advance one byte to resynchronise even if a corrupt length
                # covered the beginning of a later valid frame.
                del self.buffer[0]

        if len(self.buffer) > self.max_payload + 4:
            del self.buffer[: len(self.buffer) - (self.max_payload + 4)]
        return frames
