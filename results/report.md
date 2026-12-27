# Results

![Touchdown accuracy](accuracy.png)

| Fast-model flights | n | median | P95 | ≤0.25 m | ≤0.5 m | ≤1 m | % of return | landed on pad | hit something | wind error | wind direction | heading | truth in 95% ellipse | time home |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dead reckoning, still air assumed | 20 | crash | crash | 0% | 0% | 0% | 631.3% | 0% | 19 | 0.04 m/s | 1° | 1.3° | 0% | 13 s |
| + stored wind | 20 | 18.01 m | 31.09 m | 0% | 0% | 0% | 24.1% | 0% | 0 | 0.04 m/s | 1° | 1.1° | 88% | 66 s |
| + motor current | 20 | 17.42 m | 31.04 m | 0% | 0% | 0% | 22.9% | 0% | 0 | 0.04 m/s | 1° | 1.1° | 88% | 66 s |
| + terrain crumbs | 20 | 1.65 m | 3.26 m | 5% | 15% | 35% | 1.7% | 0% | 0 | 0.07 m/s | 1° | 1.0° | 51% | 88 s |
| + pad search (full system) | 20 | 0.39 m | 6.58 m | 35% | 55% | 70% | 0.4% | 65% | 0 | 0.07 m/s | 1° | 1.0° | 58% | 102 s |
| Full, without motor current | 20 | 0.47 m | 4.72 m | 35% | 55% | 85% | 0.5% | 65% | 1 | 0.07 m/s | 1° | 1.0° | 53% | 96 s |
| GPS never lost | 20 | 1.73 m | 2.85 m | 0% | 0% | 25% | 1.8% | 0% | 0 | 0.04 m/s | 1° | 0.9° | 2% | 91 s |
| Full, no wind | 20 | 0.38 m | 9.69 m | 30% | 65% | 75% | 0.4% | 70% | 0 | 0.05 m/s | 0° | 1.0° | 49% | 97 s |
| Full, GPS lost half way | 20 | 0.29 m | 1.26 m | 40% | 70% | 90% | 0.6% | 80% | 0 | 0.06 m/s | 1° | 1.3° | 64% | 56 s |
| Full, compass lost too | 20 | 0.72 m | crash | 35% | 45% | 55% | 0.8% | 45% | 2 | 0.09 m/s | 2° | 2.6° | 54% | 100 s |
| Full, wind shifts after loss | 20 | crash | crash | 0% | 0% | 0% | 89.5% | 0% | 11 | 0.40 m/s | 10° | 1.0° | 28% | 42 s |
| Full, gusty wind | 20 | 35.31 m | crash | 0% | 0% | 0% | 60.0% | 0% | 8 | 0.69 m/s | 17° | 1.3° | 38% | 46 s |

| Gazebo flights | n | median | P95 | ≤0.25 m | ≤0.5 m | ≤1 m | % of return | landed on pad | hit something | wind error | wind direction | heading | truth in 95% ellipse | time home |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| + pad search (full system) | 6 | 0.48 m | 2.70 m | 17% | 50% | 67% | 0.5% | 67% | 0 | 0.16 m/s | 2° | 1.0° | 48% | 96 s |
| Full, wind shifts after loss | 1 | crash | crash | 0% | 0% | 0% | 182.0% | 0% | 1 | 0.60 m/s | 17° | 0.7° | 0% | 40 s |
| Full, gusty wind | 1 | crash | crash | 0% | 0% | 0% | 105.5% | 0% | 1 | 0.69 m/s | 23° | 1.5° | 20% | 38 s |

| Gazebo flight: wind | GPS lost after | seed | touchdown error | % of return | outcome | closest obstacle | time home | |
|---|---:|---:|---:|---:|---|---:|---:|---|
| gusty | 100% | 111 | 47.94 m | 105.5% | hit something | -0.00 m | 38 s | [path](gazebo_full_gusty_1.0_111.png) |
| shift | 100% | 111 | 55.96 m | 182.0% | hit something | -0.00 m | 40 s | [path](gazebo_full_shift_1.0_111.png) |
| steady | 100% | 111 | 0.51 m | 0.6% | on the pad | 0.35 m | 91 s | [path](gazebo_full_steady_1.0_111.png) |
| steady | 100% | 112 | 0.45 m | 0.5% | on the pad | 0.34 m | 108 s | [path](gazebo_full_steady_1.0_112.png) |
| steady | 100% | 113 | 0.32 m | 0.3% | on the pad | 0.33 m | 92 s | [path](gazebo_full_steady_1.0_113.png) |
| steady | 100% | 114 | 0.24 m | 0.2% | on the pad | 0.16 m | 91 s | [path](gazebo_full_steady_1.0_114.png) |
| steady | 100% | 115 | 2.19 m | 2.4% | missed, thought it was on it | 0.41 m | 90 s | [path](gazebo_full_steady_1.0_115.png) |
| steady | 100% | 116 | 2.70 m | 2.9% | missed, thought it was on it | 0.28 m | 106 s | [path](gazebo_full_steady_1.0_116.png) |
