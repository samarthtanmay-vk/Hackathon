# Host link: GLYPH C3 ↔ dashboard laptop (USB CDC, JSON lines)

The C3 enumerates as a USB serial port (board option "USB CDC On Boot: Enabled").
There is one JSON object per line in each direction, and Wi-Fi credentials are not needed on the controller.

## Controller → host

| `t` | When | Key fields |
|---|---|---|
| `boot` | once at startup | `reset` (POWERON/WATCHDOG/BROWNOUT…), `mpu`, `mpu_who`, `camera`, `pending`, `relay_enabled` |
| `tel` | every 200 ms and on state change | `state`, `prompt`, `cycle`, `motor_cmd`, `relay_driven`, `relay_enabled`, `fault`, `vib`, `sensor_ok`, `fs`, `cam_link`, `cam_phase`, `label`, `source`, `conf`, `image_id`, `quality`, camera pose (`angle` orbit °, `focus` servo °, `target`, `moving`, `motion_mask`, `pose_age_ms`), interlocks (`tip_verified`, `camera_home`, `arm_down`, `dash_ok`, `btn_ok`), `reject` |
| `feat` | every 256 ms analysis window | `rms`, `peak`, `p2p`, `crest`, `kurt`, `grms`, `dom`, `bl/bm/bh`, `z`, `zf`, `vib`, `trip`, `active` |
| `raw` | while a cycle is active | `cycle`, `t0` (µs), `d` = flat list of [ax,ay,az] in mg and [gx,gy,gz] in 0.1 dps per sample |
| `evt` | events | `kind` (STATE, FAULT, CYCLE_START, CAM_RESULT, SENSOR_FAIL, BASELINE_SAVED…), `detail` |
| `announce` | voice prompts | `key` (DRILLING_STOP, CHANGE_TIP, READY, HEALTHY, RETRY), `text` |
| `ack` | after each command | `cmd`, `from`, `to`, `reject` |

The dashboard shows `motor_cmd`, which is what the logic wants, separately from `relay_driven`,
which is what the pin does. That keeps dry runs honest.

## Host → controller
`{"cmd":"<name>"}` where name is one of:
`stop, arm_up, arm_down, replaced, ack, restart, retry, clear_fault, label (+ "label":"NORMAL|WORN_OUT|BROKEN|NO_BIT"), learn_baseline, cancel_baseline, clear_baseline, raw_on, raw_off, status`.

There is deliberately **no start command**.
