#!/usr/bin/env python3
"""
iMOVE V3 CAN-FD protocol — Python encoder (mirrors protocol_v3.hpp)
Branch: imove-v3   Fase G v5

IMPORTANTE — round() non int():
    int(0.698 / 0.001) = int(697.9999...) = 697  ← SBAGLIATO (troncamento FP)
    round(0.698 / 0.001) = round(697.9999...) = 698  ← CORRETTO
    Con int() STEER_MAX=0.698 rad produce 697 LSB invece dei 698 attesi.
    Questo modulo usa round() in tutti i convertitori angolo→LSB (fix Fase G v5).

Encoding (da protocol.hpp upstream, C++, 2026-12-19):
  - Little-endian: LSB in byte basso (put_u16 / get_u16)
  - Rolling counter: byte 6, bits 3:0 (4-bit)
  - XOR checksum: byte 7 = XOR(byte 0–6)

Frame IDs V3:
  0x110  steer_cmd   int16  0.001 rad (+ = left)
  0x111  brake_cmd   uint16 0.01 bar
  0x112  speed_cmd   uint16 0.01 m/s
  0x113  drive_mode  watchdog 20 ms, MCU timeout 50 ms → MRC+EPB
  0x210  steer_fb    int16  0.001 rad
  0x211  brake_fb    uint16 0.01 bar
  0x212  speed_fb    uint16 0.01 m/s
"""

import struct
from typing import Optional

# ---- Frame IDs ----
STEER_CMD_ID  = 0x110
BRAKE_CMD_ID  = 0x111
SPEED_CMD_ID  = 0x112
DRIVEMODE_ID  = 0x113
STEER_FB_ID   = 0x210
BRAKE_FB_ID   = 0x211
SPEED_FB_ID   = 0x212

# ---- Scales (da protocol_v3.hpp) ----
STEER_SCALE      = 0.001   # rad / bit
BRAKE_SCALE      = 0.01    # bar / bit
SPEED_SCALE_V3   = 0.01    # m/s / bit
ACCEL_SCALE_V3   = 0.05    # m/s^2 / bit
STEER_RATE_SCALE = 0.02    # (rad/s) / bit
JERK_SCALE       = 0.05    # (m/s^3) / bit

# ---- Limiti V3 (da meccanica.py, BASSA — stime di progetto) ----
MAX_STEER_RAD = 0.698   # ±40 deg (meccanica.py STEER_MAX)
MAX_SPEED_MPS = 8.33    # 30 km/h ODD limit
MAX_BRAKE_BAR = 100.0
MAX_ACCEL_MPS2 = 2.99

# ---- Timing ----
WATCHDOG_MS  = 50   # MCU timeout per 0x113 → MRC+EPB
CMD_PERIOD_MS = 20  # periodo invio comandi


# ============================================================
#   Low-level helpers (== upstream protocol.hpp + protocol_v3.hpp)
# ============================================================

def _to_i16(value: float, scale: float) -> int:
    """Round e clamp a int16 (== upstream to_i16).

    NOTA: usa round(), non int().
    int(0.698 / 0.001) = 697  (troncamento floating point)
    round(0.698 / 0.001) = 698  (arrotondamento corretto)
    """
    raw = round(value / scale)   # FIX Fase G v5: round(), non int()
    return max(-32768, min(32767, raw))


def _to_u16(value: float, scale: float) -> int:
    """Round e clamp a uint16 (== upstream to_u16).

    NOTA: usa round(), non int().
    """
    raw = round(value / scale)   # FIX Fase G v5: round(), non int()
    return max(0, min(65535, raw))


def _to_u8(value: float, scale: float) -> int:
    """Round e clamp a uint8 (== upstream to_u8)."""
    raw = round(value / scale)
    return max(0, min(255, raw))


def _put_u16_le(data: bytearray, offset: int, value: int) -> None:
    """Little-endian uint16 (== upstream put_u16)."""
    data[offset]     = value & 0xFF
    data[offset + 1] = (value >> 8) & 0xFF


def _get_u16_le(data: bytes, offset: int) -> int:
    """Little-endian uint16 (== upstream get_u16)."""
    return data[offset] | (data[offset + 1] << 8)


def _xor_checksum(data: bytes, n: int = 7) -> int:
    """XOR dei primi n byte (== v3_xor in protocol_v3.hpp)."""
    c = 0
    for b in data[:n]:
        c ^= b
    return c


def _seal(data: bytearray, counter_4bit: int) -> None:
    """Byte 6 = counter & 0x0F, byte 7 = XOR(byte 0–6)."""
    data[6] = counter_4bit & 0x0F
    data[7] = _xor_checksum(data, 7)


# ============================================================
#   0x110 — STEER CMD
# ============================================================

def encode_steer(steer_rad: float, steer_rate_rad_s: float = 0.3,
                 mode: int = 1, counter: int = 0) -> bytes:
    """Codifica frame 0x110 STEER_CMD.

    steer_rad: angolo sterzo in rad (clampato a ±MAX_STEER_RAD)
    steer_rate_rad_s: velocità di sterzo (rad/s)
    mode: 0=disable, 1=enable
    counter: rolling counter 4-bit (0–15)

    Con STEER_MAX=0.698 rad:
        encode_steer(0.698) → steer_raw = 698 LSB  (con round())
        encode_steer(0.698) → steer_raw = 697 LSB  (con int(), SBAGLIATO)
    """
    steer_clamped = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer_rad))
    data = bytearray(8)
    _put_u16_le(data, 0, _to_i16(steer_clamped, STEER_SCALE) & 0xFFFF)
    data[2] = _to_u8(steer_rate_rad_s, STEER_RATE_SCALE)
    data[3] = mode & 0xFF
    _seal(data, counter)
    return bytes(data)


def decode_steer_cmd(payload: bytes) -> Optional[dict]:
    """Decodifica frame 0x110 STEER_CMD. Ritorna None se checksum non valido."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    steer_raw = struct.unpack_from('<h', payload, 0)[0]
    return {
        'steer_rad': steer_raw * STEER_SCALE,
        'steer_rate_rad_s': payload[2] * STEER_RATE_SCALE,
        'mode': payload[3],
    }


def decode_steer_fb(payload: bytes) -> Optional[dict]:
    """Decodifica frame 0x210 STEER_FB."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    steer_raw = struct.unpack_from('<h', payload, 0)[0]
    return {
        'steer_rad': steer_raw * STEER_SCALE,
        'status': payload[2],
    }


# ============================================================
#   0x111 — BRAKE CMD
# ============================================================

def encode_brake(pressure_bar: float, jerk_lim: float = 1.0,
                 mode: int = 0, counter: int = 0) -> bytes:
    """Codifica frame 0x111 BRAKE_CMD.

    pressure_bar: pressione frenante in bar (0–MAX_BRAKE_BAR)
    jerk_lim: limite di jerk (m/s^3)
    mode: 0=release, 1=press, 2=EPB
    counter: rolling counter 4-bit

    NOTA: usa round() anche per brake (stessa logica di steer).
    """
    pres_clamped = max(0.0, min(MAX_BRAKE_BAR, pressure_bar))
    data = bytearray(8)
    _put_u16_le(data, 0, _to_u16(pres_clamped, BRAKE_SCALE))
    data[2] = _to_u8(jerk_lim, JERK_SCALE)
    data[3] = mode & 0xFF
    _seal(data, counter)
    return bytes(data)


def decode_brake_cmd(payload: bytes) -> Optional[dict]:
    """Decodifica frame 0x111 BRAKE_CMD."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    return {
        'pressure_bar': _get_u16_le(payload, 0) * BRAKE_SCALE,
        'jerk_lim': payload[2] * JERK_SCALE,
        'mode': payload[3],
    }


def decode_brake_fb(payload: bytes) -> Optional[dict]:
    """Decodifica frame 0x211 BRAKE_FB."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    return {
        'pressure_bar': _get_u16_le(payload, 0) * BRAKE_SCALE,
        'flags': payload[2],
    }


# ============================================================
#   0x112 — SPEED CMD
# ============================================================

def encode_speed(speed_mps: float, accel_lim: float = 0.0,
                 gear: int = 0, counter: int = 0) -> bytes:
    """Codifica frame 0x112 SPEED_CMD."""
    spd_clamped = max(0.0, min(MAX_SPEED_MPS, speed_mps))
    data = bytearray(8)
    _put_u16_le(data, 0, _to_u16(spd_clamped, SPEED_SCALE_V3))
    data[2] = _to_u8(accel_lim, ACCEL_SCALE_V3)
    data[3] = gear & 0xFF
    _seal(data, counter)
    return bytes(data)


# ============================================================
#   0x113 — DRIVE MODE (watchdog)
# ============================================================

def encode_drive_mode(mode: int, estop: int, counter_8bit: int) -> bytes:
    """Codifica frame 0x113 DRIVE_MODE (watchdog 20 ms, MCU timeout 50 ms).

    mode: 0=manual, 1=supervised, 2=L4
    estop: 1=emergency stop
    counter_8bit: 8-bit rolling counter (0–255)
    """
    data = bytearray(8)
    data[0] = mode & 0xFF
    data[1] = estop & 0xFF
    data[2] = counter_8bit & 0xFF
    data[3] = data[0] ^ data[1] ^ data[2]
    return bytes(data)


# ============================================================
#   Quick self-test (python protocol_v3.py)
# ============================================================

if __name__ == '__main__':
    print("iMOVE V3 protocol_v3.py — self-test")
    print(f"round(0.698/0.001) = {round(0.698/0.001)}  (atteso: 698)")

    # T_SIM2: STEER_MAX → 698 LSB esatti
    p = encode_steer(MAX_STEER_RAD)
    steer_raw = struct.unpack_from('<h', p, 0)[0]
    expected = round(MAX_STEER_RAD / STEER_SCALE)  # = 698
    ok = steer_raw == expected
    print(f"STEER_MAX={MAX_STEER_RAD} rad → {steer_raw} LSB (atteso {expected}) {'✓' if ok else '✗ FAIL'}")

    # T_SIM4: brake 90 bar → 9000 LSB
    b = encode_brake(90.0, mode=1)
    brake_raw = _get_u16_le(b, 0)
    ok2 = brake_raw == 9000
    print(f"brake=90.0 bar → {brake_raw} LSB (atteso 9000) {'✓' if ok2 else '✗ FAIL'}")

    sys_ok = ok and ok2
    import sys
    sys.exit(0 if sys_ok else 1)
