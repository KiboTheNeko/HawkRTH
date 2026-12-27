# HawkRTH: finding the way home after losing GPS

HawkRTH brings a simulated quadrotor home when GPS drops out. It uses two protocols, one after the other:

- **BreadCrumb** maps the way out while GPS works.
- **GuideDog** flies back along that map without GPS and lands on a 5 cm raised home pad.

Everything here is simulation; nothing has flown.

## The two protocols

| | BreadCrumb | GuideDog |
|---|---|---|
| Job | Map the outbound route | Return to home (RTH) and land |
| GPS | Required | Not used |
| Runs | From take-off until GPS is lost | From GPS loss until touchdown |
| Position comes from | GPS fused with the IMU | Dead reckoning, corrected by matching terrain height to the crumbs |
| Produces | A crumb every 10 cm: position, terrain height, estimated wind | A landing at home |
| States in the code | `ALIGN`, `TAKEOFF`, `OUTBOUND` | `BRAKE`, `RETURN`, `SEARCH`, `CROSS`, `LAND` |

```mermaid
flowchart TB
    subgraph BC["BreadCrumb: mapping with GPS"]
        S1["GPS, IMU, compass,<br/>motor current"] --> E1["Kalman filter:<br/>position, velocity, wind"]
        T1["Downward ToF, IMU"] --> H1["Terrain height"]
        E1 --> C["Drop a crumb<br/>every 10 cm"]
        H1 --> C
    end

    C --> M[("Crumb trail:<br/>position, terrain height, wind")]

    subgraph GD["GuideDog: return to home without GPS"]
        S2["IMU, compass,<br/>motor current"] --> W["Competing wind models:<br/>velocity, wind"]
        T2["Downward ToF, IMU"] --> H2["Terrain height"]
        W -->|velocity| P["Particle filter:<br/>match terrain to crumbs"]
        H2 --> P
        P -->|position| R["Follow the crumbs back"]
        R --> F["Search for the raised pad"]
        F --> X["Cross the pad<br/>to pin down its centre"]
        X --> L(["Land"])
    end

    E1 ==>|"GPS lost: hand over last estimate"| W
    M -->|wind| W
    M -->|terrain height| P
    M -->|route| R
```

Both protocols steer around obstacles with the forward IR sensor while following the route, but the pad search does not.
If GuideDog's position uncertainty passes 6 m (1 sigma), it gives up and lands early instead of flying on blind.

The course runs through a small city: 33 buildings, a ring road, and trees, lamps, benches, cars, buses and people.

![The city in Gazebo](results/city.png)

![A Gazebo flight replayed in RViz](results/rviz.png)

*One of the good flights (0.24 m from home). Red: true path. Blue: where the drone thought it was. Arrows: stored wind.*

## Results

The project target was, in steady wind of 2 m/s or less: median touchdown ≤0.5 m, 95th percentile ≤1 m, no collisions.
**It is not met.** The full system hit nothing in steady wind, but its worst flights miss by metres.

Full system in the city, seeds never used for tuning:

| Condition | Simulator | Flights | Median miss | Within 1 m | Hit something |
|---|---|---:|---:|---:|---:|
| Steady wind, GPS lost at the far end | fast model | 20 | 0.39 m | 70% | 0 |
| Steady wind, GPS lost at the far end | Gazebo | 6 | 0.48 m | 67% | 0 |
| Steady wind, GPS lost half way | fast model | 20 | 0.29 m | 90% | 0 |
| Steady wind, compass lost too | fast model | 20 | 0.72 m | 55% | 2 |
| Wind shifts after GPS loss | fast model | 20 | crash | 0% | 11 |
| Gusty wind | fast model | 20 | 35 m | 0% | 8 |
| Shifting or gusty wind | Gazebo | 2 | crash | 0% | 2 |

**Once the drone is lost, the city makes it crash.** Before the buildings were added, the same 40 shifting and gusty
fast-model flights had 3 collisions; now they have 19. In steady wind with the compass working, the full system's 40
flights are identical to before, because it never strays as far as the buildings.

Six Gazebo flights are too few to rely on. Ten on the open course had a median miss of 1.79 m, the worst 47 m; Gazebo
runs are not repeatable, and nothing in the city should make navigation better, so do not read the difference as an improvement.

All tables and one path plot per Gazebo flight: [results/report.md](results/report.md). The results from before the
buildings were added are in [results/open_course/report.md](results/open_course/report.md).

![Touchdown accuracy by method](results/accuracy.png)

What each part adds (fast model, median miss): dead reckoning crashes in 19 of 20 flights, plus stored wind 18 m, plus
terrain matching 1.7 m, plus pad search 0.39 m. **Motor current sensing added no measurable benefit** (18.0 m to 17.4 m,
and the full system does about as well without it).

## Run it

Needs Podman and a local image `localhost/spray-sim:gz` with ROS 2 Jazzy, Gazebo Harmonic and RViz2. The image is not
included.

```bash
./launch.sh                        # asks what to run
./run.sh fly                       # Gazebo flight, live in RViz (GAZEBO_GUI=1 also opens Gazebo)
./run.sh headless steady 1.0 111   # wind, fraction of the route before GPS loss, seed
./run.sh replay results/gazebo_full_steady_1.0_114.csv 8
python3 scripts/check.py           # self-checks
python3 scripts/batch.py --seeds 20   # fast-model comparison, then: python3 scripts/report.py
```

The Python scripts outside the container need NumPy and Matplotlib. Gazebo runs are not repeatable (same seed, different
flight); fast-model runs are. `batch.py` skips flights already in `results/batch.jsonl`, so delete it after changing code.

## How it works

- [scripts/navigator.py](scripts/navigator.py): both protocols. Kalman filter, competing wind models, particle filter that matches terrain
  height against the crumbs, and the pad search. It never sees simulator truth.
- [scripts/sensors.py](scripts/sensors.py): the only place truth is turned into noisy readings.
- Rotor drag makes the accelerometer sense airspeed, which is what makes wind estimation possible without a wind sensor.
- [config/course.json](config/course.json): the 100 m course and the city around it. `buildings` are footprint, height and
  style; `props` are rows of trees, lamps, cars and so on, whose shapes are in [scripts/course.py](scripts/course.py).
  After editing either file run `python3 scripts/make_course.py`, which rewrites
  [worlds/guidedog_100m.sdf](worlds/guidedog_100m.sdf), then `check.py`. Gazebo, the fast model, the collision score and RViz
  all use the same shapes.

## Limits

- Wind is uniform over the course, and there is no ground effect. Buildings do not shelter or funnel it, and they do not
  block or reflect GPS.
- City objects stay 7 m off the route and 11 m from home, and nothing moves. The pad search flies sideways without looking,
  so obstacles near home would be hit.
- Contact physics covers only objects that start below 1 m, since the drone flies at 1 m.
- The city makes Gazebo about 3.5 times slower than the open course did.
- A change of about 0.5 m/s in the wind goes unnoticed; shifting and gusty wind are unsolved.
- Terrain matching assumes the ground continues about 6 m to each side of the outbound trail; the course is built that way.
- The 1.2 m wide pad is something the drone's real surroundings would have to provide.
- Sensor errors (tilt, drag calibration, current spread) are assumed values, not measured on hardware.
- GPS and compass are not on the DroneDevil parts list, and their weight on a 58 g drone is not checked.

## Next steps

An optical-flow sensor would measure ground velocity directly and is the most promising fix for drift and changing wind.
A long cross-shaped home marker would be easier to find than a small disc. Neither has been tried.
