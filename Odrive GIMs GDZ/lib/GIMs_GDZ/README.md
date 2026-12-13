# SRT GDZ CAN Motor Library — Project Brief

**Status:** Interface proposal; not yet implemented or validated on hardware.

## 1. Purpose

Develop a reusable C++ library for controlling the **SteadyWin GIMs GDZ driver family** over the manufacturer's **custom Classical CAN protocol**. The library is intended for future Swinburne Rover Team students and should follow existing SRT motor-library conventions where they remain appropriate.

## 2. Contents
 3. Setup: 
    3.1 Setup of inbuilt software 

    make sure RS485 A- and RS485 B- are connected to positivre
    3.2 Setup of Esp32-s3

## 2. Scope and requirements

- Dedicated files: `SRT_CAN_GIMs_GDZ.h` and `SRT_CAN_GIMs_GDZ.cpp`.
- Support multiple GDZ devices, each with a configured device address.
- Use a caller-supplied CAN transmit callback and a `process_msg()` receive entry point, consistent with the 2026 SRT code.
- Commands: motor output disable, position, velocity, torque, controlled stop (semantics to be agreed), acceleration and deceleration configuration, and relevant manufacturer fault-clearing functions.
- Feedback: position, velocity, Q-axis current, temperature, operating status and fault codes.
- Preserve applicable names from `SRT_OdriveMtr`, including `begin`, `process_msg`, `stop`, `set_ip_pos`, `set_ip_vel`, `set_ip_torq`, `set_traj_accel_limits`, and `clear_errors`. Do not copy ODrive-specific semantics where the GDZ protocol differs.
- No ROS 2, joystick, Ethernet, or other upstream command handling in this library.
- No TWAI initialization or direct `twai_transmit()` calls in the GDZ library.
- Hardware safety system, emergency-stop integration and application-level communication-loss policies are outside this initial implementation; these are **not** claims that the motor is safe to run without them.

## 3. Target hardware

| Item | Decision |
|---|---|
| Microcontroller | Waveshare ESP32-S3-ETH |
| Firmware environment | PlatformIO; Arduino/ESP-IDF framework choice and version to be confirmed |
| CAN controller | ESP32-S3 built-in TWAI peripheral, configured by the application using the Espressif TWAI driver (`driver/twai.h`, subject to framework version) |
| CAN bitrate | 500 kbit/s |
| CAN TX / RX | GPIO 16 / GPIO 18 (verify board pin availability) |
| Physical transceiver | Adafruit CAN Pal (TJA1051T/3), powered from 3.3 V logic supply |
| Motor driver family | GDZ34 / GDZ468 / GDZ810 |
| Power | 40 V selected, within the user's available 12–40 V range; confirm individual driver/motor ratings |
| Bus | Shared physical CAN bus with existing SRT motor protocols |

**Transceiver wiring (proposed, verify board headers):** ESP32 GPIO16 (TWAI TX) → CAN Pal TX; GPIO18 (TWAI RX) ← CAN Pal RX; ESP32 3V3 → CAN Pal Vcc; GND → GND; CAN Pal H/L → bus CANH/CANL. The CAN Pal SLNT pin must not be asserted for normal transmission. Enable the onboard 120 Ω termination only if the CAN Pal is at a physical bus end and that end is not already terminated. Do not connect the motor’s 40 V supply to the CAN Pal Vcc. See [Adafruit pinouts](https://learn.adafruit.com/adafruit-can-pal/pinouts).

**TWAI library boundary:** The application/shared transport layer initialises and operates Espressif TWAI, then passes CAN frames to the GDZ library through the existing callback and `process_msg()` interface. The GDZ library itself does not initialise TWAI.

**Before connecting motors:** verify supply voltage, CAN transceiver logic levels, common reference, termination, node addresses and bus-wide identifier collisions. CAN arbitration identifiers—not only device addresses—must be checked against the existing ODrive and CANopen traffic.

## 4. CAN protocol summary

**Authoritative source:** Manufacturer `GDZ-CAN Communication Protocol.pdf`, Custom CAN communication protocol **V3.10b2 (2026-06-09)**, included in the supplied GDZ documentation archive.

- Classical CAN, standard **11-bit identifiers** and up to **8 data bytes**.
- Multi-byte protocol fields use **little-endian** representation unless otherwise specified.
- Manufacturer default bitrate is **1 Mbit/s**, so configure the motor drivers for **500 kbit/s** before using the target bus.
- Device addresses range from **1–254**. `0x00` is broadcast; `0xFF` is a common address that can elicit multiple responses. Avoid both in normal per-motor operation.
- The manufacturer accepts commands addressed to `Dev_addr` or `(0x100 | Dev_addr)` and replies using `Dev_addr`. The proposed library defaults to the latter for command direction separation, subject to bus-wide collision review.
- Protocol commands are identified in the frame payload, not by applying ODrive's CAN-ID layout.

### Relevant manufacturer commands

| Code | Manufacturer function | Proposed library use |
|---|---|---|
| `0xA1` | Read Q-axis current | Current feedback |
| `0xA2` | Read rotational speed | Velocity feedback |
| `0xA3` | Read single/multi-turn position | Position feedback |
| `0xA4` | Read temperature, current, speed, single-turn position | Combined telemetry |
| `0xAE` | Read bus voltage/current, temperature, operating mode and faults | Status feedback |
| `0xAF` | Clear faults | `clear_errors()` |
| `0xB0` | Read torque constant | Nm conversion support |
| `0xB5` | Speed-mode acceleration | Velocity ramp configuration |
| `0xC0` | Q-axis current control | `set_ip_torq()` after Nm-to-current conversion |
| `0xC1` | Velocity control | `set_ip_vel()` |
| `0xC2` | Absolute position control | `set_ip_pos()` |
| `0xC3` | Relative position control | Optional relative-position method |
| `0xCF` | Disable output, motor free/uncontrolled | `disable_output()`; **not an emergency stop** |
| `0xD0` / `0xD1` | Trapezoidal acceleration/deceleration | `set_traj_accel_limits()` |
| `0xDA` | Trapezoidal-profile position control | `set_traj_pos()` |

Exact frame layouts, field scaling, signedness, command/reply rules and unit conversion factors must be implemented from the corresponding protocol pages and verified against manufacturer examples. This brief is not an executable protocol specification.

## 5. Proposed repository layout

```text
GDZ_Project/
├── README.md
├── platformio.ini                  # To be configured
├── src/
│   └── main.cpp                    # Application / shared CAN setup (future)
├── lib/
│   └── SRT_CAN_GIMs_GDZ/
│       ├── SRT_CAN_GIMs_GDZ.h      # Proposed public interface
│       └── SRT_CAN_GIMs_GDZ.cpp    # Future implementation
├── docs/
│   ├── protocol.md                 # Command/frame reference (future)
│   └── wiring.md                   # Hardware wiring (future)
└── test/                            # Protocol encoder/decoder tests (future)
```

## 6. Public API principles

1. Public position in **rad**, velocity in **rad/s**, acceleration/deceleration in **rad/s²**, and torque in **Nm**.
2. Clearly distinguish **motor-shaft** units from **gearbox output-shaft** units. Proposed default: motor-shaft SI units; gearbox conversion belongs in an explicit optional configuration layer.
3. Cache decoded feedback in a documented structure. Track whether a field has ever been received, rather than interpreting an initial zero as a real measurement.
4. Reject malformed frames and invalid arguments instead of silently truncating them.
5. Keep the callback compatible with the existing SRT `int (*)(uint16_t, uint8_t, uint8_t*, bool)` signature initially; define its success/error contract.
6. Keep transport errors separate from motor-reported faults. `process_msg()` must distinguish unrelated frames from invalid GDZ frames.
7. Do not assume that `stop()`, output disable, fault clear and hardware E-stop are interchangeable.
8. Do not infer physical torque without a valid manufacturer torque constant.

See `lib/SRT_CAN_GIMs_GDZ/SRT_CAN_GIMs_GDZ.h` for a **declaration-only interface proposal**. It is not ready to compile/link as a working library.

## 7. Proposed development and verification stages

1. Confirm motor firmware protocol, device address, 500 kbit/s configuration, transceiver and board pins.
2. Confirm all message payload layouts and manufacturer scaling, especially signed positions, velocity, current and torque constant.
3. Implement pure encoding/decoding helpers with tests using manufacturer examples; verify byte order, length and numeric limits.
4. Integrate the caller-supplied transmit callback and `process_msg()` routing.
5. Test feedback queries and fault/status decoding before commanding movement.
6. Test control commands on the manufacturer's test setup with an independent means of stopping the motor.
7. Confirm coexistence with SRT ODrive/CANopen traffic on the shared bus.

**Acceptance criteria (proposed):** independently address multiple GDZ drivers; correctly encode/decode every supported command and feedback type; preserve SI-unit semantics; reject malformed messages; and document all known unsupported operations and firmware differences.

## 8. Learning resources

- [CAN Bus Introduction — CSS Electronics](https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial)
- [CAN introduction video provided by the project author](https://www.youtube.com/watch?v=aAR7xyTaXIo)
- [Adafruit CAN Pal pinouts](https://learn.adafruit.com/adafruit-can-pal/pinouts)
- [Adafruit CAN Pal product listing](https://core-electronics.com.au/adafruit-can-pal-can-bus-transciever-tja1051t3.html)
- [Waveshare ESP32-S3-ETH documentation](https://docs.waveshare.com/ESP32-S3-ETH)
- [ESP32-S3 TWAI driver documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/twai.html)
- [PlatformIO quick start](https://docs.platformio.org/en/latest/core/quickstart.html)
- [PlatformIO private libraries](https://docs.platformio.org/en/latest/librarymanager/creating.html)
- Existing SRT source: `2026 Season/SRT_Odrive/` and `2026 Season/SRT_OpenCan/` in the supplied `SRT_CAN_Motor-main.zip`.
- Manufacturer: `2. CAN/GDZ-CAN Communication Protocol.pdf` in the supplied driver documentation archive (retain a licensed/internal copy or an approved link).

## 9. Outstanding decisions

- Exact GDZ motor models and rated voltage/current/torque; firmware revisions.
- Verified GPIO 16/18 pin mapping and availability on ESP32-S3-ETH, plus physical CAN wiring and termination.
- Exact application framework and pinned PlatformIO dependencies.
- Gear ratio convention, motor-shaft versus output-shaft control, and torque constant source.
- Whether a stop means zero-velocity command, trajectory deceleration, or output disable.
- Which manufacturer operation should represent enable/arm; do not invent an enable command.
- CAN-ID allocation and filters across all three SRT protocols.
- Whether velocity-mode acceleration and trapezoidal-profile acceleration share an API or remain distinct.
- Final details of the public callback return codes and feedback validity/timestamps.
