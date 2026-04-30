# Preflight Console

The preflight console is a small polling UART command interface intended for
ground use over the ST-LINK virtual COM port. On the current Nucleo-based
build, the platform console resolves to the BSP COM1 UART. On flight hardware,
the platform layer should expose the ST-LINK VCP UART directly, expected to be
USART3 once CubeMX generation is updated.

## Availability

The console is only part of the flight application contract in these states:

- `Idle`: all preflight commands are available.
- `Armed`: only status/fault reads and `disarm` are intended to remain useful.

After launch detection moves the state machine out of `Armed`, the rocket is
assumed to no longer have a console connection. No launched-state behavior may
depend on console input or output.

## Commands

Commands are newline-delimited and case-insensitive.

| Command | State | Effect |
| --- | --- | --- |
| `status` | `Idle`, `Armed` | Prints sensor initialization, preflight action states, armability, and fault summary. |
| `tare_baro` | `Idle` | Requests barometer tare. |
| `calibrate_imu` | `Idle` | Requests IMU bias calibration. |
| `arm` | `Idle` | Arms only when required preflight checks are complete. |
| `disarm` | `Armed` | Returns to `Idle` and resets all preflight checks. |
| `read_faults` | `Idle`, `Armed` | Prints sticky fault mask and decoded fault names. |
| `clear_faults` | `Idle` | Clears sticky fault flags after operator review. |

`tare_imu` is intentionally not implemented yet. It is reserved for future
attitude taring, where an already-calibrated IMU reading is corrected so the
current rocket orientation is treated as vertical.

## Faults

Fault flags are persistent flight-state/log data, not the same thing as
FreeRTOS task notification bits. Notification bits are transient heartbeat IPC
from tasks to the supervisor. Fault flags record what the supervisor has
observed during the run and remain set until `clear_faults` or reboot.

In `Armed`, any supervised task heartbeat fault disarms the rocket and resets
preflight. After launch, stale control or IMU heartbeats force `NoControl`;
stale barometer heartbeats are recorded without changing control state.
