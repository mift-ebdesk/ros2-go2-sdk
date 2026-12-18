# go2_elrs

`go2_elrs` is the ROS 2 CRSF receiver package for the Unitree Go2 workspace. It reads ExpressLRS/CRSF channel frames from a UART, translates the configured sticks and speed controls into a `geometry_msgs/msg/Twist`, and emits one-shot posture events for the controller. Launch orchestration lives in [`go2_bringup`](../go2_bringup/launch/go2_elrs.launch.py), while this package owns the receiver executable, configuration, and tests.

## Development history and decisions

This section records the design choices and debugging findings made while bringing up ELRS control.

1. **Channel mapping was aligned with the transmitter.** CH4 is the yaw-speed cap, CH5 is the enable switch, and CH6 is the translation-speed cap. This corrected the earlier mismatch between channel labels and intended behavior.
2. **Receiver behavior was kept intentionally small.** The node runs at the configured 50 Hz rate, maps axes and potentiometers, and publishes through the existing velocity mux path. Review found no need for performance-oriented restructuring. Cleanup instead focused on removing unused state, synchronizing fallback values with YAML, and correcting stale logging/documentation.
3. **Launch ownership was consolidated.** The package-specific launch file was moved into `go2_bringup` so launch entry points use the workspace's common launch configuration/factory pattern. The ELRS package remains responsible for the receiver implementation and its parameters.
4. **Posture controls were added as momentary events.** CH7 publishes `/elrs/stand_up` and CH8 publishes `/elrs/stand_down`, each as a one-shot `std_msgs/msg/Empty` event. Both require fresh receiver frames and CH5 enabled. A stable release is required before the gate arms and after each event; a held button therefore does not repeat.
5. **CH8 troubleshooting exposed active-low buttons.** The transmitter showed approximately 2000 µs released and 1000 µs pressed. Those are converted PWM readings, not the raw 11-bit CRSF values compared by the gate. The receiver now logs raw and converted CH5/CH7/CH8 values so thresholds can be checked against the actual frame data. Defaults use raw press `<= 400` and release `>= 1500`; verify these on the target receiver before enabling robot motion.
6. **Opposing posture requests were serialized.** The controller accepts the first StandUp or StandDown request immediately, then drops repeated or opposing posture requests for five seconds. This is a steady-clock, send-time lockout shared across joystick and ELRS inputs; it is not confirmation that the robot completed the action. Hello/Content retain their separate two-second cooldown. Simultaneous CH7/CH8 press edges in one CRSF frame are rejected because a frame does not encode which button was pressed first.
7. **Delayed stand behavior was made safer around sit requests.** StandUp schedules BalanceStand after two seconds. Any StandDown event cancels a pending BalanceStand, even if the StandDown command itself is rejected during the posture lockout.

## Channel map

CRSF channels in the table are one-based. The current defaults are in [`config/crsf_receiver.yaml`](config/crsf_receiver.yaml).

| Channel | Function | Behavior |
|---|---|---|
| CH1 | Lateral stick | Publishes `Twist.linear.y` |
| CH2 | Forward/back stick | Publishes `Twist.linear.x` |
| CH3 | Yaw stick | Publishes `Twist.angular.z` |
| CH4 | Yaw-speed cap | Potentiometer maps to configured yaw-speed limits |
| CH5 | Enable switch | Only the high position enables ELRS input and posture events |
| CH6 | Translation-speed cap | Potentiometer maps to configured translation-speed limits |
| CH7 | StandUp button | Active-low momentary posture event |
| CH8 | StandDown/sit button | Active-low momentary posture event |
| CH9 | Headlight switch | Low disables the headlight; high enables it |

Translation speed is capped by the configured limit on the combined planar velocity magnitude. Axis direction, channel endpoints, deadband, and speed limits are configurable; the shipped calibration values are starting points, not a substitute for checking the radio.

## Runtime behavior

### Velocity input and failover

The receiver publishes the configured output topic (default `/cmd_vel_elrs`) while it has a fresh CRSF frame and CH5 is high. When input is disabled, stale, or unavailable, the receiver publishes a zero transition and stops refreshing that input so the velocity mux can fail over to lower-priority sources. This is source failover, not an emergency stop that blocks all other command sources.

### Posture events

- `/elrs/stand_up` maps to the controller's Unitree StandUp request (API 1004).
- `/elrs/stand_down` maps to StandDown/sit (API 1005).
- The receiver gate requires CH5 high, fresh frames, three stable frames by default, and both buttons stably released before arming/re-arming.
- Holding a button does not repeat. If both press edges debounce in the same frame, neither event is published and the gate resets to require release before another action.
- The controller driver must be running to consume these events and publish Unitree sport requests. The receiver-only launch does not start the controller.
- The controller's five-second posture lockout is a blind guard interval. Requests during it are dropped, not queued; no action-completion acknowledgement is currently used.

### Headlight switch

CH9 controls headlight brightness through the controller's VUI client. The receiver converts CH9's raw CRSF value to calibrated PWM microseconds before comparing it with `headlight_on_threshold_us` (default `1500`). The low position publishes `false` and the high position publishes `true` on `/elrs/headlight_enabled`. CH5 must be high and CRSF frames must be fresh; each position must remain stable for `headlight_debounce_frames` (default `3`) before a state change is published. Repeated frames in the same position do not produce repeated commands. Disabling CH5 or losing fresh frames holds the last headlight state.

The controller maps `false` to `headlight_off_brightness_level` (default `0`) and `true` to `headlight_on_brightness_level` (default `8` on a 0–10 scale). Manual commands use `/headlight/brightness_command` (`std_msgs/msg/Int32`, values 0–10) or `/headlight/enabled_command` (`std_msgs/msg/Bool`). State is reported on `/headlight/brightness` and `/headlight/enabled`. Brightness `0` selects the minimum/default green state; electrical darkness has not been confirmed. No brightness command is sent on controller startup or shutdown.

## Configuration

| Parameter | Default | Purpose |
|---|---:|---|
| `device` | `/dev/ttyTHS1` | CRSF UART device |
| `baud_rate` | `420000` | CRSF UART baud rate |
| `output_topic` | `/cmd_vel_elrs` | ELRS velocity topic |
| `publish_rate_hz` | `50.0` | Receiver timer frequency |
| `frame_timeout_sec` | `0.25` | Maximum age for a valid RC frame |
| `enable_high_threshold` | `1500` | Raw CRSF value at/above which CH5 is enabled |
| `action_pressed_threshold` | `400` | Active-low raw button press threshold |
| `action_released_threshold` | `1500` | Active-low raw button release threshold |
| `action_debounce_frames` | `3` | Consecutive frames required for button transitions |
| `headlight_channel` | `9` | One-based CRSF channel for the headlight switch; must not conflict with another configured control channel |
| `headlight_on_threshold_us` | `1500` | Converted PWM threshold; values at/above this mean high/on |
| `headlight_debounce_frames` | `3` | Consecutive fresh, CH5-enabled frames required for a CH9 position change |

The active-low thresholds must satisfy `pressed < released`. Monitor the receiver's raw-value diagnostics and adjust these values for the actual transmitter/receiver output before permitting actuation. PWM microseconds and raw CRSF values are different units and must not be used interchangeably.

## Launching

Launch files are maintained in [`go2_bringup`](../go2_bringup/launch). The receiver can be included alongside the controller in a supported remote/full bringup launch, or started alone for channel diagnostics. When launched alone, posture events have no controller subscriber unless a driver is started separately.

See the workspace [ELRS launch and integration notes](../../README.md#elrs-crsf-remote) for the supported launch entry points and mux context.

## Build and tests

From the workspace root, source ROS 2 Humble and build the receiver together with its bringup dependencies:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to go2_bringup --symlink-install
```

Run the receiver's decoder and channel-mapping tests:

```bash
colcon test --packages-select go2_elrs
colcon test-result --verbose
```

The channel-mapping tests cover axis/pot mapping, active-low button debounce and hysteresis, boot-held/release-to-arm behavior, CH5 gating, one-shot events, and simultaneous press rejection. The controller's posture-guard test is [`test_posture_command_guard.cpp`](../go2_controller/test/test_posture_command_guard.cpp).

## Hardware validation and safety

1. Confirm the selected YAML and executable are the ones actually running on the target.
2. With the robot secured and no actuation test underway, inspect raw CH5/CH7/CH8 readings and the receiver's `ENABLED`/gate diagnostics. Confirm released and pressed values fall on the intended sides of the thresholds. Check CH9 PWM conversion against the configured microsecond threshold.
3. Verify `/elrs/stand_down` and `/elrs/stand_up` event publication and controller subscriptions before checking `/api/sport/request` for API IDs 1005 and 1004.
4. Check CH5 positions, frame timeout, UART-loss behavior, velocity mux failover, one-shot/re-arm behavior, and the five-second controller lockout before any motion tests. For the headlight, verify low selects level 0, high selects level 8, a manual level 10 command works, and repeated CH9 frames do not repeat VUI requests. Confirm CH5 disable and stale frames hold the lamp state.
5. Perform actuation tests only with the robot safely restrained and the area clear. Confirm target UART pinout, voltage compatibility (3.3 V signaling), permissions, and carrier/device-tree configuration; never connect 5 V UART signals directly.

This documentation describes the software behavior currently implemented. It does not certify transmitter calibration, UART wiring, Unitree command completion, or robot safety behavior on a specific hardware setup.
