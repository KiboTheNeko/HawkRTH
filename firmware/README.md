# HawkRTH firmware for ArduCopter

ArduCopter 4.7.3 with the two HawkRTH protocols built in:

- **BreadCrumb** records terrain height and wind along the way out, in any flight mode, while there is GPS.
- **GuideDog** is a new flight mode (number 29) that follows that trail home without GPS and lands on the home pad.

**This has only flown in simulation.** The simulator runs the real ArduCopter code, but the airframe, the sensors and
the ground are models. Read [Before the first flight](#before-the-first-flight) before putting it on a drone.

## Results in simulation

100 m course through a small city, 38 flights with seeds that were never used for tuning ([all tables](sim/results.md)):

| Condition | Flights | Median miss | Worst | Within 1 m | Hit something |
|---|---:|---:|---:|---:|---:|
| Steady 2 m/s wind, GPS lost at the far end | 10 | 0.31 m | 4.49 m | 8 | 0 |
| Steady 2 m/s wind, GPS lost half way | 10 | 0.28 m | 6.58 m | 9 | 0 |
| No wind | 5 | 0.14 m | 0.64 m | 5 | 0 |
| **Wind shifts after GPS loss** | 5 | crash | crash | 0 | **5** |
| **Gusty wind** | 5 | 42 m | crash | 0 | **1** |
| Stock ArduCopter, steady wind | 3 | 71 m | 73 m | 0 | 0 |

Stock ArduCopter lands about where it lost GPS. **In changing wind that is the safer choice**: GuideDog flies on with a wrong
position and can hit something. Set `HAWK_AUTO 0` on such days.

## What it needs

| Part | Why | Example |
|---|---|---|
| Flight controller with 2 MB flash, STM32H7 | Room for the code and enough speed for the filters | MatekH743, KakuteH7 |
| GPS and compass | BreadCrumb maps with them. The compass is still used after GPS is lost | |
| Downward ToF range finder | Terrain height, the only thing that corrects the position without GPS | VL53L1X |
| ESC with bidirectional DShot | Motor speed, which rotor drag depends on. Optional but recommended | 4-in-1 BLHeli_S flashed with [Bluejay](https://github.com/bird-sanctuary/bluejay) |
| 1 to 5 forward ToF sensors | Steers around obstacles. Without one it flies blind | |
| A round home pad, 1.2 m wide and 5 cm high | GuideDog finds home by its edge | |

Motor **speed** replaces the motor current used in the Python simulation. A BLHeli_S 4-in-1 reports no current per motor,
speed says more directly what the drag depends on, and current had shown no measurable benefit.

VL53L1X sensors lose most of their range in direct sunlight. GuideDog flies about 1 m above the ground, so check the range outdoors.

## Build

Needs Podman and about 4 GB of disk space. Everything is downloaded into `build/`.

```bash
firmware/build.sh MatekH743-bdshot      # any ArduPilot board; -bdshot for motor speed on all four outputs
firmware/build.sh sitl                  # the simulator
```

Firmware ends up in `build/firmware/`: load the `.apj` with Mission Planner or QGroundControl, or flash `_with_bl.hex`
over DFU if the board does not run ArduPilot yet.

## Set up

```
HAWK_ENABLE 1            # then reboot
FLTMODE6 29              # GuideDog on a switch

RNGFND1_TYPE 16          # VL53L1X
RNGFND1_ORIENT 25        # down
RNGFND1_MIN 0.02
RNGFND1_MAX 4
RNGFND1_GNDCLR 0.05      # m from the sensor to the ground when landed: measure it
RNGFND2_ORIENT 0         # forward sensors, numbered from right to left

MOT_PWM_TYPE 5           # DShot300
SERVO_BLH_AUTO 1
SERVO_BLH_BDMASK 15      # motor speed from outputs 1 to 4
SERVO_BLH_POLES 14       # count the magnets
```

| Parameter | Default | Meaning |
|---|---:|---|
| `HAWK_ENABLE` | 0 | Record a trail and allow GuideDog |
| `HAWK_AUTO` | 1 | Switch to GuideDog when GPS is lost in a mode that needs a position |
| `HAWK_DRAG` | 0.303 | Rotor drag, 1/s. **Measure it** |
| `HAWK_RPM` | 0 | Average motor RPM in hover. 0 ignores motor speed. **Measure it** |
| `HAWK_PAD_R`, `HAWK_PAD_H` | 0.6, 0.05 | Pad radius and height in m. Radius 0: no pad, land where home is estimated to be |
| `HAWK_ALT` | 1.0 | Return height above home in m. It stays at least 0.6 m above higher ground |
| `HAWK_LEN` | 200 | Trail length there is memory for, in m, at 300 bytes each |

`HAWK_RPM`: hover for a minute in still air and average the four `ESC.RPM` curves of the log.

`HAWK_DRAG`: in still air, fly straight and level at a steady 3 m/s or so in both directions along each axis. In the log,
divide the horizontal accelerometer reading (`IMU.AccX` or `AccY`, less its value in hover) by the speed. The
default is the simulated airframe's.

## In flight

1. Put the drone on the pad and wait for GPS. Home is the average GPS position before take-off.
2. Fly in any mode, about 1 m above the ground. The ground station says `BreadCrumb: mapping`.
3. When GPS is lost in Loiter, Auto, Guided or another mode that needs a position, it changes to GuideDog. In Stabilize and
   AltHold nothing happens until the pilot selects it.
4. The pilot can take over by changing mode at any time. It does not switch by itself a second time in the same flight.

Once GuideDog is flying it carries on through a radio or ground station failsafe; ArduPilot's other failsafes stay as they are.
If its position uncertainty passes 6 m it lands where it is.

## Before the first flight

- Tune the drone first. GuideDog relies on ArduPilot's attitude and height control.
- Measure `HAWK_DRAG` and `HAWK_RPM`.
- Fly with GPS and look at the `HAWK` messages in the log: `PE`, `PN` should follow the GPS and `WE`, `WN` the real wind.
- Replay that log: `firmware/env.sh python3 firmware/sim/replay.py flight.BIN`.
- Select GuideDog by hand with GPS still working, at low height, over soft ground, with nobody near and a finger on the mode switch.

## Limits

- Changing or gusty wind is unsolved. It drifts away and can hit things.
- It only knows where it is from steps in the ground. Over flat ground there is nothing to correct the drift.
- Terrain is assumed to look the same up to about 6 m on both sides of the trail.
- The pad search flies sideways without looking.
- Only ArduCopter is supported so far. The core is written to be reused for PX4.

## Simulate

```bash
firmware/build.sh sitl
firmware/env.sh python3 firmware/sim/mission.py --wind steady --seed 1 --verbose     # one flight, about 45 s
firmware/env.sh python3 firmware/sim/campaign.py --jobs 3                            # rewrites results.md
python3 firmware/core/bench.py                                                       # the core alone against the Python original
```

Runs are not repeatable: the same seed gives the same errors and wind but a slightly different flight. `campaign.py` skips
flights already in `flights.jsonl`, so delete it after changing the firmware.

## How it is built

- [core/](core/): the navigation itself in plain C++, ported from [navigator.py](../scripts/navigator.py) and
  [planner.py](../scripts/planner.py). Knows nothing about ArduPilot. New here: once GPS is gone it carries its own roll and pitch
  on the gyro, because ArduPilot's drift by up to a degree then, and that was enough to lose the way.
- [ardupilot/ArduCopter/](ardupilot/ArduCopter/): the flight mode. Samples sensors at 50 Hz, runs the core in a
  low-priority thread, and flies the velocity it asks for.
- [ardupilot/copter-4.7.3.patch](ardupilot/copter-4.7.3.patch): the hooks in ArduCopter.
- [sim/](sim/): the simulated quad and the flights.

## Licence

The files here are MIT like the rest of the repository. ArduPilot is GPL-3.0, so a compiled firmware is too:
whoever passes one on has to offer its source.
