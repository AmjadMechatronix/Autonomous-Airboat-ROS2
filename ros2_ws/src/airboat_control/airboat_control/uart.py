"""ESP32-S3 frame: $AB,<seq>,<v_ms>,<hdg_rad>,<mode>*<CRC8>\\n

CRC-8: polynomial 0x07, init 0x00, over the ASCII bytes between '$' and '*',
written as two upper-case hex digits. The project documents do not fix the
polynomial; this is the choice the firmware must match.
"""

WATCHDOG_S = 0.5


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(seq: int, v_ms: float, hdg_rad: float, mode: str) -> bytes:
    body = f"AB,{seq % 65536},{v_ms:.3f},{hdg_rad:.4f},{mode}"
    return f"${body}*{crc8(body.encode()):02X}\n".encode()


def decode(frame: bytes):
    """Return (seq, v_ms, hdg_rad, mode) or None if the frame is invalid."""
    try:
        text = frame.decode("ascii").strip()
        body, check = text[1:].rsplit("*", 1)
        if text[0] != "$" or int(check, 16) != crc8(body.encode()):
            return None
        tag, seq, v, hdg, mode = body.split(",")
        if tag != "AB":
            return None
        return int(seq), float(v), float(hdg), mode
    except (UnicodeDecodeError, ValueError, IndexError):
        return None


class Watchdog:
    """Expired until the first valid frame, and again after timeout_s of silence."""

    def __init__(self, timeout_s: float = WATCHDOG_S):
        self.timeout_s, self.last = timeout_s, None

    def feed(self, now_s: float):
        self.last = now_s

    def expired(self, now_s: float) -> bool:
        return self.last is None or now_s - self.last >= self.timeout_s
