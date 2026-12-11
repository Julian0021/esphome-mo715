# esphome-mo715

ESPHome component for an ESP32-C3 board that controls a Tedsen MO715 roller door controller.

The board presses OPEN and CLOSE through relays, opens the stop circuit (BS) through a third relay and measures the motor current of both directions with current transformers. From this the component derives the door position, the end positions and motor faults.

> [!WARNING]
> The component is written for one specific board. Its pins and the current measurement are fixed in [mo715.h](components/mo715/mo715.h). It is not a safety device and does not replace a safety edge or a light barrier. The motor wires carry 230 V.

## Requirements

- ESP32-C3 with the `esp-idf` framework
- MO715 in latching mode (DIP5 = ON)
- Motor with its own limit switches

| GPIO | Function |
| --- | --- |
| 3 | Relay OPEN |
| 4 | Relay CLOSE |
| 5 | Relay BS, normally closed contact in the stop circuit |
| 0 | Motor current OPEN (ADC1) |
| 1 | Motor current CLOSE (ADC1) |

## Usage

```yaml
esp32:
  variant: esp32c3
  framework:
    type: esp-idf

external_components:
  - source: github://Julian0021/esphome-mo715@v1.0.1
    components: [mo715]

cover:
  - platform: mo715
    name: Door
    device_class: shutter

sensor:
  - platform: mo715
    current_open:
      name: Motor current OPEN
    current_close:
      name: Motor current CLOSE
    last_run_time:
      name: Last run time
    travel_time_open:
      name: Travel time OPEN
    travel_time_close:
      name: Travel time CLOSE

binary_sensor:
  - platform: mo715
    motor_open:
      name: Motor OPEN
    motor_close:
      name: Motor CLOSE
    limit_open:
      name: Upper end position
    limit_closed:
      name: Lower end position

text_sensor:
  - platform: mo715
    calibration:
      name: Calibration
    fault:
      name: Fault

switch:
  - platform: mo715
    lock:
      name: Lock
    fault_detection:
      name: Fault detection

button:
  - platform: mo715
    calibration:
      name: Calibration run
```

### Cover options

| Option | Default | Meaning |
| --- | --- | --- |
| `pulse_duration` | `220ms` | Relay pulse for OPEN and CLOSE, 50 to 500 ms |
| `relay_release_time` | `50ms` | Pause between two pulses, at least 50 ms |
| `restart_delay` | `600ms` | Pause after the motor stops or BS closes, at least 600 ms |
| `start_timeout` | `6s` | Time for the motor current to appear after a pulse |
| `mv_per_ampere` | `49.9` | Scale of the current measurement at the ADC |
| `motor_threshold` | `0.8` | Current in A above which the motor counts as running |
| `max_current` | `2.0` | Current in A above which the motor counts as blocked |
| `travel_time_open`, `travel_time_close` | `30s` | Travel times until the door is calibrated |

## Calibration

The calibration button runs the door CLOSE, OPEN and CLOSE between the limit switches and stores the travel times in flash. The door moves over its full height, so keep it in sight.

A run that ends without an own stop counts as reaching the end when the computed travel lies within 5 % of it, or 15 % before the calibration. On three calibrated doors it missed the end by at most 0.93 %.

If the 24 V supply fails, the motor stops at once while the board keeps running on its buffer capacitor for up to 9 s. Its current then ends as it does at the limit switch. The component therefore stores an end position only 20 s after detecting it, and a calibration step counts only after the motor has stood still for 20 s.

The position also depends on `SLAT_LEAD_MS` and `OPENING_CURVE_K` in [mo715.h](components/mo715/mo715.h). They were measured on one type of door (3.5 m high, slats that unfold before the door lifts). Other doors need their own values.

## Fault detection

The fault detection sets the lock, which holds the stop circuit open, in three cases:

- The current stays above `max_current` for 0.5 s. The first second after the start is ignored.
- A run takes more than 20 % longer than the calibrated travel time. This check is off without a calibration and during a calibration run.
- Current still flows 10 s after a stop.

While the lock is on, the door does not react to remote controls and push buttons either. The lock and the reason survive a restart. Releasing the lock acknowledges the fault. The `fault_detection` switch turns the detection off; without this entity there is no detection.

## License

[Apache License 2.0](LICENSE)
