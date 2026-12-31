# Changelog — avp-vehicle-interface (fork imove-v3)

## [Fase G v5] — 2026-12-31

### Fix: round() invece di int() nell'encoder steer e brake

**Causa radice**  
Il calcolo `int(angle / STEER_SCALE)` tronca verso zero il risultato floating point.
Per `STEER_MAX = 0.698 rad` e `STEER_SCALE = 0.001 rad/bit`:

```
0.698 / 0.001 = 697.9999999999999...  (aritmetica IEEE 754)
int(697.9999...) = 697  ← SBAGLIATO (1 LSB di errore)
round(697.9999...) = 698  ← CORRETTO
```

Lo stesso errore poteva manifestarsi nell'encoder brake per valori analoghi.

**Comportamento prima del fix**  
- `encode_steer(0.698)` produceva 697 LSB.  
- T_SIM2 tollerava `delta <= 1`, quindi il test passava anche con l'encoder sbagliato.

**Comportamento dopo il fix**  
- `encode_steer(0.698)` produce 698 LSB.  
- T_SIM2 richiede `delta == 0`: fallisce esplicitamente se l'encoder usa `int()`.

**File modificati**  
- `test/test_v3_sil_vcan0.py`: header aggiornato a "Fase G v5"; T_SIM2 con `delta == 0`.
- `src/avp_can_protocol/protocol_v3.py` (**nuovo**): encoder Python autonomo che specchia
  `protocol_v3.hpp`, con `round()` esplicito e commento che documenta il fix.

**Verifica**  
T_SIM1–T_SIM4 tutti PASS (vedere output test headless nella PR).

---

## [Fase G v4] — 2026-12-19

- V3 protocol extensions: `protocol_v3.hpp` (C++), `test_v3_sil_vcan0.py` (Python SIL).  
- Correzione endian rispetto a Fase G v3: big-endian → little-endian (da `put_u16` upstream).  
- Frame set V3: 0x110–0x113 (CMD), 0x210–0x212 (FB).  
- Parametri in `params_v3.yaml` (BASSA — stime da meccanica.py).

## [main] — 2026-12-15

- Autoware-compatible SocketCAN vehicle interface (`vehicle_interface_node.cpp`).
- Mock vehicle (`mock_vehicle_node.cpp`) per test SIL su vcan0.
- Gear logic, rolling counter, XOR checksum.
