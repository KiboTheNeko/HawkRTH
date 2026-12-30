# Simulated ArduCopter flights

The real ArduCopter 4.7.3 code with BreadCrumb and GuideDog, flown by `campaign.py`. A miss is the distance
from touchdown to the centre of the home pad (radius 0.6 m). A flight that hits
something or never lands counts as a miss. Seeds start at 101; the filters were tuned on lower ones.

| Condition | Flights | Median miss | Worst | Within 1 m | On the pad | Hit something |
|---|---:|---:|---:|---:|---:|---:|
| Steady 2 m/s wind, GPS lost at the far end | 10 | 0.31 m | 4.49 m | 8 | 8 | 0 |
| Steady 2 m/s wind, GPS lost half way | 10 | 0.28 m | 6.58 m | 9 | 8 | 0 |
| No wind | 5 | 0.14 m | 0.64 m | 5 | 4 | 0 |
| Wind shifts after GPS loss | 5 | crash | crash | 0 | 0 | 5 |
| Gusty wind | 5 | 41.76 m | crash | 0 | 0 | 1 |
| Stock ArduCopter, steady wind | 3 | 71.02 m | 72.58 m | 0 | 0 | 0 |
