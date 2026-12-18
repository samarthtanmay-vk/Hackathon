# DrillSense state machine

Code: `firmware/glyph_c3/drill_bit_monitor/src/core/state_machine.cpp` (pure C++, 12 host tests).
**The motor command is true only in RUNNING.** The relay follows it inside the same call that
changed the state.

```mermaid
stateDiagram-v2
    [*] --> SELF_TEST
    SELF_TEST --> IDLE: pass
    SELF_TEST --> AWAIT_ARM_UP: pass + inspection was pending at power loss
    SELF_TEST --> FAULT_LOCKOUT: fail (no MPU)
    IDLE --> RUNNING: physical button (sensor healthy)
    RUNNING --> IDLE: button / dashboard stop
    RUNNING --> SPINDOWN: vibration trip (relay off)
    RUNNING --> FAULT_LOCKOUT: sensor failure (relay off)
    SPINDOWN --> AWAIT_ARM_UP: MPU quiet, or 3 s timeout (marked unconfirmed)
    AWAIT_ARM_UP --> INSPECTING: operator confirms arm up
    INSPECTING --> INSPECTING: UNKNOWN / fail, 1 auto retry
    INSPECTING --> RESULT_REVIEW: NORMAL, or UNKNOWN after retry
    INSPECTING --> AWAIT_REPLACEMENT: WORN_OUT / BROKEN / NO_BIT
    RESULT_REVIEW --> RETURN_HOME: acknowledge (only after NORMAL)
    RESULT_REVIEW --> INSPECTING: retry (after UNKNOWN)
    RESULT_REVIEW --> AWAIT_REPLACEMENT: operator labels WORN_OUT / BROKEN / NO_BIT
    RESULT_REVIEW --> VERIFYING: "replaced anyway"
    AWAIT_REPLACEMENT --> VERIFYING: operator confirms new tip
    VERIFYING --> RETURN_HOME: NORMAL (tip verified)
    VERIFYING --> AWAIT_REPLACEMENT: anything else
    RETURN_HOME --> AWAIT_ARM_DOWN: camera confirms home
    AWAIT_ARM_DOWN --> READY_TO_RESTART: operator confirms arm lowered
    READY_TO_RESTART --> RUNNING: dashboard confirm AND button press, within 30 s
    FAULT_LOCKOUT --> AWAIT_ARM_UP: clear (sensor OK, inspection pending)
    FAULT_LOCKOUT --> IDLE: clear (sensor OK, nothing pending)
```

## Operator inputs
| Input | Meaning |
|---|---|
| Button short press | start (IDLE) · stop (RUNNING) · restart half-confirmation (READY_TO_RESTART) |
| Button long press (2 s) | "confirm": arm up, tip replaced, arm down, acknowledge NORMAL, retry, clear fault |
| Dashboard | the same confirmations, plus stop and labels. **It can never start the motor.** |

## Invariants (each one has a unit test)
- Boot, reset, self-test failure and every state other than RUNNING mean the motor is OFF.
- The dashboard alone never starts the motor, in IDLE or in READY_TO_RESTART.
- Restart needs both confirmations within the window, and the tip verified, the camera home and the arm down.
- UNKNOWN is never treated as NORMAL, and acknowledging an UNKNOWN does nothing.
- Camera failures can't clear a fault or move the workflow forward.
- A failed replacement verification keeps the motor locked.
- A sensor failure while running stops the motor and still requires inspection.
- A reboot during a pending inspection comes back in AWAIT_ARM_UP, not IDLE.
