# GLYPH C3 ↔ ESP32-CAM UART protocol (v1)

UART: C3 UART0 (GPIO21 TX, GPIO20 RX) ↔ CAM UART0 (GPIO3 RX, GPIO1 TX), 115200 8N1.
Code: `firmware/shared/ds_protocol.{h,cpp}`. It's copied into both sketches by
`tools/sync_shared.py`, and a unit test fails if the copies drift.

## Frame

| Bytes | Field | Notes |
|---|---|---|
| 0–1 | `A5 5A` | sync |
| 2 | type | see below |
| 3–4 | cycle_id | u16 LE, the drilling cycle this belongs to |
| 5 | seq | u8, the request sequence; replies echo it |
| 6 | len | payload length, max 48 |
| 7.. | payload | fixed little-endian fields |
| last 2 | CRC-16/CCITT-FALSE | over type..payload (poly 0x1021, init 0xFFFF) |

The parser resynchronises on the next `A5 5A` after any CRC or framing error. That matters
because both chips print ROM boot logs on these exact pins at every reset.

## Messages

| Type | Code | Direction | Payload |
|---|---|---|---|
| INSPECTION_REQUEST | 0x01 | C3→CAM | mode u8 (0 fault, 1 replacement verify), attempt u8 |
| CAMERA_READY | 0x02 | CAM→C3 | protocol_version u8, flags u8 (1 camera ok, 2 motion enabled, 4 Wi-Fi, 8 has reference) |
| IMAGE_CAPTURED | 0x03 | CAM→C3 | image_id u16, jpeg_len u32, quality u8, sharpness u16, brightness u8 |
| CLASSIFICATION_RESULT | 0x04 | CAM→C3 | label u8, confidence u8 (255 = not available), image_id u16, source u8, diff u16 |
| INSPECTION_FAILED | 0x05 | CAM→C3 | reason u8 (1 camera init, 2 capture, 3 quality, 4 motion, 5 busy, 6 bad request) |
| SERVO_HOME | 0x06 | C3→CAM request (no payload); CAM→C3 reply: status u8, angle i16 |
| SERVO_POSITIONED | 0x07 | CAM→C3 | status u8 (0 OK, 1 SKIPPED_MOTION_DISABLED, 2 FAILED), angle i16 |
| ERROR | 0x08 | either | code u8 |
| PING | 0x09 | C3→CAM | none; the CAM answers CAMERA_READY (and a MOTION_PROGRESS with the resting pose) |
| MOTION_PROGRESS | 0x0A | CAM→C3 | orbit_deg i16, focus_deg i16, target_deg i16, moving u8, enabled_mask u8 (1 stepper, 2 focus servo). Sent about every 100 ms while moving and once at the end. **Informational only: it never counts as "positioned".** The angles are commanded and open-loop. |

Labels: 0 NORMAL, 1 WORN_OUT, 2 BROKEN, 3 NO_BIT, 4 UNKNOWN.
Sources: 0 none, 1 reference compare, 2 on-board model, 3 host model, 4 operator.

## Sequences

Inspection:
```
C3  INSPECTION_REQUEST(cycle, seq, mode)  ──▶
    ◀── SERVO_POSITIONED(status)            (SKIPPED when motion is disabled)
    ◀── IMAGE_CAPTURED(id, quality…)
    ◀── CLASSIFICATION_RESULT(label…)   or   INSPECTION_FAILED(reason)
```
Homing: `SERVO_HOME ──▶ ◀── SERVO_HOME(status, angle)`. SKIPPED counts as home (the camera never moved).

## Reliability rules (all unit-tested)
- **Nothing counts as done until the camera says so.** Sending a command is never success.
- Replies must match **both** cycle_id and seq. Anything else is counted as stale and ignored.
- No reply within 1.5 s → resend with the **same** seq, up to 2 times. The CAM de-duplicates by
  (cycle, seq) and replays its cached replies instead of redoing the work.
- Whole-inspection timeout 20 s, homing 15 s → CAM_FAILED / CAM_HOME_FAILED.
- A failure or timeout never clears a fault. The FSM stays locked and asks for a retry or a
  decision from the operator.
- PING every 2 s while idle. The link counts as down after 6 s without CAMERA_READY.
- The camera link is never in the motor-stop path. Shutdown doesn't wait for UART.
