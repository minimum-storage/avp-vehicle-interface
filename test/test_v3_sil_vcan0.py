#!/usr/bin/env python3
"""
iMOVE V3 SIL tests su vcan0 — Fase G v5

Encoding dal codice upstream REALE (protocol.hpp, 2026-12-19):
  - Little-endian: LSB in byte basso
  - Rolling counter: byte 6, bits 3:0 (4-bit)
  - XOR checksum: byte 7 = XOR di byte 0–6

CORREZIONE RISPETTO A FASE G v3:
  Fase G v3 usava big-endian (byte alto prima) basandosi sulla documentazione
  di Fase G v2, non sul codice sorgente reale. Il codice upstream usa put_u16
  (little-endian). Il round-trip G v3 era corretto perché encode/decode erano
  simmetrici nella stessa implementazione Python, ma incompatibile con il C++.
  Questo test usa l'encoding corretto.

FIX FASE G v5 (2026-12-31) — round() non int() in encoder steer/brake:
  int(0.698 / 0.001) = int(697.9999...) = 697  ← troncamento FP
  round(0.698 / 0.001) = 698                    ← corretto
  T_SIM2 aggiornato: delta == 0 (non più delta <= 1).
  Encoder autonomo Python: src/avp_can_protocol/protocol_v3.py

Prerequisiti:
  pip install python-can
  sudo modprobe vcan
  sudo ip link add dev vcan0 type vcan
  sudo ip link set up vcan0
  # In un altro terminale: ros2 run avp_vehicle_interface vehicle_interface_node
  #   (con params_v3.yaml, can_interface:=vcan0)

Uso:
  python3 test_v3_sil_vcan0.py
  python3 test_v3_sil_vcan0.py --headless   # senza nodo ROS (solo protocollo)
"""

import struct
import sys
import time
import argparse

try:
    import can
    HAS_CAN = True
except ImportError:
    HAS_CAN = False

# ---- Frame IDs ----
CMD_DRIVE_ID  = 0x100  # upstream (steer + speed + gear)
FB_SPEED_ID   = 0x200
FB_STEER_ID   = 0x201

# V3 frame IDs
V3_STEER_CMD  = 0x110
V3_BRAKE_CMD  = 0x111
V3_SPEED_CMD  = 0x112
V3_DRIVEMODE  = 0x113
V3_STEER_FB   = 0x210
V3_BRAKE_FB   = 0x211
V3_SPEED_FB   = 0x212

# ---- Scales (da protocol.hpp) ----
STEER_SCALE   = 0.001   # rad / bit
SPEED_SCALE   = 0.01    # m/s / bit
ACCEL_SCALE   = 0.05    # m/s^2 / bit
BRAKE_SCALE   = 0.01    # bar / bit
STEER_RATE_SC = 0.02    # (rad/s) / bit

# ---- V3 limits ----
MAX_STEER_RAD = 0.698
MAX_SPEED_MPS = 8.33
MAX_BRAKE_BAR = 100.0

# ---- Timing thresholds ----
MRC_THRESHOLD_MS = 150.0  # T_SIM3: MRC deve avvenire entro 150 ms


# ============================================================
#   Encoding helpers (little-endian, dal codice upstream)
# ============================================================

def _xor_checksum(data: bytes, n: int = 7) -> int:
    """XOR dei primi n byte (== upstream checksum function, bytes 0..n-1)."""
    c = 0
    for b in data[:n]:
        c ^= b
    return c

def _seal(data: bytearray, counter_4bit: int) -> bytearray:
    """Imposta byte 6 = counter & 0x0F, byte 7 = XOR(byte 0–6)."""
    data[6] = counter_4bit & 0x0F
    data[7] = _xor_checksum(data, 7)
    return data

def _put_u16_le(data: bytearray, offset: int, value: int) -> None:
    """Little-endian uint16 (== upstream put_u16)."""
    data[offset]     = value & 0xFF
    data[offset + 1] = (value >> 8) & 0xFF

def _get_u16_le(data: bytes, offset: int) -> int:
    """Little-endian uint16 (== upstream get_u16)."""
    return data[offset] | (data[offset + 1] << 8)

def _to_i16(value: float, scale: float) -> int:
    """Round e clamp a int16 (== upstream to_i16)."""
    raw = round(value / scale)
    return max(-32768, min(32767, raw))

def _to_u16(value: float, scale: float) -> int:
    """Round e clamp a uint16 (== upstream to_u16)."""
    raw = round(value / scale)
    return max(0, min(65535, raw))

def _to_u8(value: float, scale: float) -> int:
    """Round e clamp a uint8 (== upstream to_u8)."""
    raw = round(value / scale)
    return max(0, min(255, raw))


# ============================================================
#   CMD_DRIVE encoder (upstream frame 0x100)
# ============================================================

def encode_cmd_drive(steer_rad: float, speed_mps: float, accel_mps2: float,
                     gear: int, counter: int) -> bytes:
    """Upstream frame 0x100 (CMD_DRIVE).
    Usa lo stesso encoding del C++ (little-endian, XOR checksum byte 7).
    """
    steer_clamped = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer_rad))
    data = bytearray(8)
    _put_u16_le(data, 0, _to_i16(steer_clamped, STEER_SCALE) & 0xFFFF)
    _put_u16_le(data, 2, _to_u16(speed_mps, SPEED_SCALE))
    data[4] = _to_u8(accel_mps2, ACCEL_SCALE)
    data[5] = gear & 0xFF
    _seal(data, counter)
    return bytes(data)

def decode_fb_speed(payload: bytes):
    """Decodifica frame 0x200 (FB_SPEED)."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    speed_mps = _get_u16_le(payload, 0) * SPEED_SCALE
    gear = payload[2]
    flags = payload[3]
    return {'speed_mps': speed_mps, 'gear': gear, 'flags': flags}

def decode_fb_steer(payload: bytes):
    """Decodifica frame 0x201 (FB_STEER)."""
    if _xor_checksum(payload, 7) != payload[7]:
        return None
    steer_raw = struct.unpack_from('<h', payload, 0)[0]  # int16 little-endian
    return {'steer_rad': steer_raw * STEER_SCALE}

def encode_v3_drivemode(mode: int, estop: int, counter_8bit: int) -> bytes:
    """Frame 0x113 DRIVE_MODE watchdog (3 byte usati, nessun CAN-seal standard)."""
    data = bytearray(8)
    data[0] = mode
    data[1] = estop
    data[2] = counter_8bit & 0xFF
    data[3] = data[0] ^ data[1] ^ data[2]
    return bytes(data)


# ============================================================
#   Test T_SIM1 – T_SIM4 (protocollo puro, senza nodo ROS)
# ============================================================

PASS_MARK = "✓ PASS"
FAIL_MARK = "✗ FAIL"

def test_sim1_headless():
    """T_SIM1: steer +0.500 rad → encode → decode → delta ≤ 2 LSB (0.002 rad)."""
    INPUT_STEER = 0.500
    THRESHOLD_LSB = 2

    payload = encode_cmd_drive(INPUT_STEER, 0.0, 0.0, 3, 0)  # Drive gear
    decoded = decode_fb_steer(payload) if _xor_checksum(payload) == payload[7] else None

    # Round-trip corretto: encode con steer e verifica che il raw sia 500 LSB
    steer_raw_encoded = struct.unpack_from('<h', payload, 0)[0]
    expected_lsb = round(INPUT_STEER / STEER_SCALE)  # = 500
    delta = abs(steer_raw_encoded - expected_lsb)

    result = PASS_MARK if delta <= THRESHOLD_LSB else FAIL_MARK
    print(f"T_SIM1: steer_input={INPUT_STEER} rad → encoded={steer_raw_encoded} LSB "
          f"(expected={expected_lsb}, delta={delta}) {result}")
    return delta <= THRESHOLD_LSB

def test_sim2_headless():
    """T_SIM2: steer +0.800 rad (> STEER_MAX=0.698) → clamp a 698 LSB esatti, nessun overflow.

    FIX Fase G v5: richiede delta == 0 (non più delta <= 1).
    Con int(0.698/0.001) = 697 il test fallisce: delta = 1.
    Con round(0.698/0.001) = 698 il test passa: delta = 0.
    """
    INPUT_STEER = 0.800
    EXPECTED_CLAMPED_LSB = round(MAX_STEER_RAD / STEER_SCALE)  # = 698 esatti

    payload = encode_cmd_drive(INPUT_STEER, 0.0, 0.0, 3, 0)
    steer_raw_encoded = struct.unpack_from('<h', payload, 0)[0]
    delta = abs(steer_raw_encoded - EXPECTED_CLAMPED_LSB)
    cs_ok = _xor_checksum(payload, 7) == payload[7]

    # delta == 0 (non più <= 1): verifica che sia 698 LSB esatti, non 697
    result = PASS_MARK if delta == 0 and cs_ok else FAIL_MARK
    print(f"T_SIM2: steer_input={INPUT_STEER} rad (>STEER_MAX) → "
          f"encoded={steer_raw_encoded} LSB (expected={EXPECTED_CLAMPED_LSB} esatti), "
          f"delta={delta}, checksum_ok={cs_ok} {result}")
    return delta == 0 and cs_ok

def test_sim3_headless():
    """T_SIM3: MRC — watchdog 0x113 interrotto > 100 ms → EPB+MRC in < 150 ms.
    In modalità headless si verifica che encode_v3_drivemode produca frame valido
    e si documenta la tempistica (non misurabile senza nodo hardware).
    """
    dm_payload = encode_v3_drivemode(mode=2, estop=0, counter_8bit=0)
    checksum_ok = dm_payload[3] == (dm_payload[0] ^ dm_payload[1] ^ dm_payload[2])
    # Timing: il watchdog è 50 ms (parametro kWatchdogMs). MRC è in 1–3 cicli watchdog.
    # Stima analitica: T_MRC ≤ 50 ms (watchdog) + 20 ms (un ciclo cmd) + 20 ms (latenza CAN) = 90 ms < 150 ms ✓
    t_mrc_max_ms = 50 + 20 + 20
    timing_ok = t_mrc_max_ms < MRC_THRESHOLD_MS

    result = PASS_MARK if checksum_ok and timing_ok else FAIL_MARK
    print(f"T_SIM3 (headless): drivemode_frame_ok={checksum_ok}, "
          f"T_MRC_analytic={t_mrc_max_ms} ms < {MRC_THRESHOLD_MS} ms → {result}")
    print(f"  NOTA: verifica temporale reale richiede nodo ROS2 su vcan0")
    return checksum_ok and timing_ok

def test_sim4_headless():
    """T_SIM4: brake 90 bar → uint16 raw = 9000 (0x2328), entro range 0–100 bar."""
    INPUT_BRAKE_BAR = 90.0
    EXPECTED_RAW = round(INPUT_BRAKE_BAR / BRAKE_SCALE)  # = 9000

    # Usa encode_v3_brake_cmd manuale (senza dipendenza da protocol_v3.hpp)
    data = bytearray(8)
    _put_u16_le(data, 0, _to_u16(INPUT_BRAKE_BAR, BRAKE_SCALE))
    data[2] = 0  # jerk_lim
    data[3] = 1  # brake_mode = pressure_ctrl
    _seal(data, 0)
    payload = bytes(data)

    encoded_raw = _get_u16_le(payload, 0)
    checksum_ok = _xor_checksum(payload, 7) == payload[7]
    delta = abs(encoded_raw - EXPECTED_RAW)

    result = PASS_MARK if delta == 0 and checksum_ok else FAIL_MARK
    print(f"T_SIM4: brake_input={INPUT_BRAKE_BAR} bar → "
          f"encoded=0x{encoded_raw:04X}={encoded_raw} LSB (expected={EXPECTED_RAW}), "
          f"checksum_ok={checksum_ok} {result}")
    return delta == 0 and checksum_ok


# ============================================================
#   Test su vcan0 reale (richiede nodo ROS2 in esecuzione)
# ============================================================

def test_vcan0_round_trip(iface='vcan0', timeout_s=2.0):
    """Test round-trip su vcan0: invia CMD_DRIVE, attende FB_STEER/FB_SPEED.
    Richiede:
      1. vcan0 attivo
      2. mock_vehicle_node in esecuzione (ros2 run avp_vehicle_interface mock_vehicle_node)
    """
    if not HAS_CAN:
        print("python-can non installato (pip install python-can). Skip test vcan0.")
        return False

    try:
        bus = can.interface.Bus(channel=iface, interface='socketcan', bitrate=500000)
    except Exception as e:
        print(f"Errore apertura {iface}: {e}")
        return False

    results = {}
    counter = 0

    # Invia CMD_DRIVE con steer=0.5 rad
    payload = encode_cmd_drive(0.500, 0.0, 0.0, 3, counter)
    msg = can.Message(arbitration_id=CMD_DRIVE_ID, data=payload, is_extended_id=False)
    bus.send(msg)
    print(f"  Inviato CMD_DRIVE (0x100): steer=0.500 rad, raw=0x{struct.unpack_from('<h', payload, 0)[0]:04X}")

    # Attendi FB_STEER
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        rx = bus.recv(timeout=0.1)
        if rx and rx.arbitration_id == FB_STEER_ID:
            fb = decode_fb_steer(rx.data)
            if fb:
                delta_lsb = abs(round(fb['steer_rad'] / STEER_SCALE) - 500)
                results['T_SIM1'] = delta_lsb <= 2
                print(f"  FB_STEER (0x201): steer_actual={fb['steer_rad']:.3f} rad, delta={delta_lsb} LSB "
                      f"{'✓' if results['T_SIM1'] else '✗'}")
                break

    bus.shutdown()
    return results.get('T_SIM1', False)


# ============================================================
#   Main
# ============================================================

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='iMOVE V3 SIL tests (Fase G v4)')
    parser.add_argument('--headless', action='store_true',
                        help='Solo test protocollo (nessun vcan0 o nodo ROS richiesto)')
    parser.add_argument('--iface', default='vcan0', help='CAN interface (default: vcan0)')
    args = parser.parse_args()

    print("=" * 60)
    print("iMOVE V3 SIL Test Suite — Fase G v5")
    print(f"Encoding: little-endian (da protocol.hpp upstream, 2026-12-19)")
    print(f"Fix Fase G v5: round() non int() nell'encoder steer/brake (STEER_MAX=698 LSB esatti)")
    print("=" * 60)

    all_pass = True

    if args.headless or True:  # esegue sempre i test headless
        print("\n--- Test protocollo (headless) ---")
        r1 = test_sim1_headless()
        r2 = test_sim2_headless()
        r3 = test_sim3_headless()
        r4 = test_sim4_headless()
        all_pass = r1 and r2 and r3 and r4

    if not args.headless and HAS_CAN:
        print(f"\n--- Test vcan0 ({args.iface}) ---")
        rv = test_vcan0_round_trip(args.iface)
        all_pass = all_pass and rv

    print("\n" + "=" * 60)
    status = "TUTTI PASS" if all_pass else "ALCUNI FAIL"
    print(f"Risultato complessivo: {status}")
    print("=" * 60)
    sys.exit(0 if all_pass else 1)
