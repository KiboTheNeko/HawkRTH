# Results

![Touchdown accuracy](accuracy.png)

| Fast-model flights | n | median | P95 | ≤0.25 m | ≤0.5 m | ≤1 m | % of return | landed on pad | hit pillar | wind error | wind direction | heading | truth in 95% ellipse | time home |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dead reckoning, still air assumed | 20 | 165.72 m | 171.31 m | 0% | 0% | 0% | 93.5% | 0% | 0 | 0.04 m/s | 1° | 1.0° | 0% | 83 s |
| + stored wind | 20 | 18.01 m | 26.98 m | 0% | 0% | 0% | 24.1% | 0% | 0 | 0.04 m/s | 1° | 1.1° | 88% | 66 s |
| + motor current | 20 | 17.42 m | 26.98 m | 0% | 0% | 0% | 22.9% | 0% | 0 | 0.04 m/s | 1° | 1.1° | 88% | 66 s |
| + terrain crumbs | 20 | 1.65 m | 3.26 m | 5% | 15% | 35% | 1.7% | 0% | 0 | 0.07 m/s | 1° | 1.0° | 51% | 88 s |
| + pad search (full system) | 20 | 0.39 m | 6.58 m | 35% | 55% | 70% | 0.4% | 65% | 0 | 0.07 m/s | 1° | 1.0° | 58% | 102 s |
| Full, without motor current | 20 | 0.47 m | 4.72 m | 35% | 55% | 85% | 0.5% | 65% | 0 | 0.07 m/s | 1° | 1.0° | 53% | 100 s |
| GPS never lost | 20 | 1.73 m | 2.85 m | 0% | 0% | 25% | 1.8% | 0% | 0 | 0.04 m/s | 1° | 0.9° | 2% | 91 s |
| Full, no wind | 20 | 0.38 m | 9.69 m | 30% | 65% | 75% | 0.4% | 70% | 0 | 0.06 m/s | 0° | 1.0° | 49% | 97 s |
| Full, GPS lost half way | 20 | 0.29 m | 1.26 m | 40% | 70% | 90% | 0.6% | 80% | 0 | 0.06 m/s | 1° | 1.3° | 64% | 56 s |
| Full, compass lost too | 20 | 0.72 m | 10.22 m | 35% | 45% | 55% | 0.8% | 45% | 0 | 0.09 m/s | 2° | 2.7° | 54% | 102 s |
| Full, wind shifts after loss | 20 | 34.46 m | crash | 0% | 0% | 0% | 67.6% | 0% | 2 | 0.48 m/s | 11° | 1.0° | 27% | 47 s |
| Full, gusty wind | 20 | 29.63 m | 52.46 m | 0% | 0% | 0% | 52.5% | 0% | 1 | 0.71 m/s | 18° | 1.4° | 37% | 50 s |

| Gazebo flights | n | median | P95 | ≤0.25 m | ≤0.5 m | ≤1 m | % of return | landed on pad | hit pillar | wind error | wind direction | heading | truth in 95% ellipse | time home |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| + pad search (full system) | 10 | 1.79 m | 47.23 m | 10% | 20% | 30% | 2.0% | 20% | 0 | 0.17 m/s | 2° | 1.2° | 47% | 96 s |
| Full, no wind | 2 | 1.04 m | 1.61 m | 0% | 50% | 50% | 1.1% | 50% | 0 | 0.08 m/s | 0° | 1.4° | 52% | 94 s |
| Full, GPS lost half way | 5 | 0.88 m | 5.21 m | 20% | 20% | 60% | 1.9% | 20% | 0 | 0.09 m/s | 1° | 0.9° | 58% | 58 s |
| Full, wind shifts after loss | 2 | 52.40 m | 53.69 m | 0% | 0% | 0% | 143.1% | 0% | 0 | 0.62 m/s | 13° | 1.4° | 0% | 39 s |
| Full, gusty wind | 2 | 19.13 m | 28.49 m | 0% | 0% | 0% | 24.4% | 0% | 0 | 0.92 m/s | 41° | 1.4° | 3% | 50 s |

| Gazebo flight: wind | GPS lost after | seed | touchdown error | % of return | outcome | closest pillar gap | time home | |
|---|---:|---:|---:|---:|---|---:|---:|---|
| calm | 100% | 111 | 0.47 m | 0.5% | on the pad | 0.34 m | 95 s | [path](gazebo_full_calm_1.0_111.png) |
| calm | 100% | 112 | 1.61 m | 1.8% | missed, thought it was on it | 0.19 m | 92 s | [path](gazebo_full_calm_1.0_112.png) |
| gusty | 100% | 111 | 9.78 m | 13.9% | gave up: lost | 0.36 m | 49 s | [path](gazebo_full_gusty_1.0_111.png) |
| gusty | 100% | 112 | 28.49 m | 34.8% | gave up: lost | 0.31 m | 51 s | [path](gazebo_full_gusty_1.0_112.png) |
| shift | 100% | 111 | 53.69 m | 167.4% | gave up: lost | 0.33 m | 36 s | [path](gazebo_full_shift_1.0_111.png) |
| shift | 100% | 112 | 51.11 m | 118.9% | gave up: lost | 0.33 m | 42 s | [path](gazebo_full_shift_1.0_112.png) |
| steady | 50% | 111 | 5.21 m | 11.2% | missed, thought it was on it | 0.37 m | 52 s | [path](gazebo_full_steady_0.5_111.png) |
| steady | 50% | 112 | 0.20 m | 0.4% | on the pad | 0.33 m | 62 s | [path](gazebo_full_steady_0.5_112.png) |
| steady | 50% | 113 | 3.57 m | 7.8% | missed, thought it was on it | 0.31 m | 60 s | [path](gazebo_full_steady_0.5_113.png) |
| steady | 50% | 114 | 0.86 m | 1.8% | missed, thought it was on it | 0.17 m | 62 s | [path](gazebo_full_steady_0.5_114.png) |
| steady | 50% | 115 | 0.88 m | 1.9% | missed, thought it was on it | 0.40 m | 51 s | [path](gazebo_full_steady_0.5_115.png) |
| steady | 100% | 111 | 0.22 m | 0.2% | on the pad | 0.32 m | 94 s | [path](gazebo_full_steady_1.0_111.png) |
| steady | 100% | 112 | 6.77 m | 7.2% | gave up: lost | 0.28 m | 116 s | [path](gazebo_full_steady_1.0_112.png) |
| steady | 100% | 113 | 4.12 m | 4.6% | missed, thought it was on it | 0.27 m | 86 s | [path](gazebo_full_steady_1.0_113.png) |
| steady | 100% | 114 | 0.75 m | 0.8% | missed, thought it was on it | 0.20 m | 104 s | [path](gazebo_full_steady_1.0_114.png) |
| steady | 100% | 115 | 2.63 m | 2.9% | gave up: lost | 0.36 m | 109 s | [path](gazebo_full_steady_1.0_115.png) |
| steady | 100% | 116 | 0.36 m | 0.4% | on the pad | 0.31 m | 89 s | [path](gazebo_full_steady_1.0_116.png) |
| steady | 100% | 117 | 1.32 m | 1.5% | missed, thought it was on it | 0.02 m | 102 s | [path](gazebo_full_steady_1.0_117.png) |
| steady | 100% | 118 | 47.23 m | 75.5% | gave up: lost | 0.37 m | 69 s | [path](gazebo_full_steady_1.0_118.png) |
| steady | 100% | 119 | 1.29 m | 1.3% | missed, thought it was on it | 0.07 m | 98 s | [path](gazebo_full_steady_1.0_119.png) |
| steady | 100% | 120 | 2.25 m | 2.4% | missed, thought it was on it | 0.31 m | 90 s | [path](gazebo_full_steady_1.0_120.png) |
