# Posted speed limits on the LA loop: network la-sandbox-net-04 (v01)

December 12, 2026. Asked for by Hudson after the road audit (project file `i10-lane-drop/road-layout-audit-v01.md`), on the
condition that it adds no heavy traffic build-up. The values are `traffic/la_sandbox.SPEED_LIMITS`.

## What changed

Before (net-03 and earlier): 65 mph on every mainline way, 45 mph on every ramp and connector.

- **55 mph** on CA 110 (Harbor Freeway) and the I-10 express lanes, 28 ways of the model: OpenStreetMap tags 25 of them
  55 mph; the untagged pieces of the same two roads get the road's limit. I-10 and I-110 south of the interchange stay 65.
- **Ramps**: OpenStreetMap tags almost none, so a ramp's limit is what its tightest curve allows, v = sqrt(2.5 m/s2 x R),
  R the smallest radius through three points 25 m apart, rounded down to 5 mph, at least 25 mph, at most the 45 mph it had.
  31 of 92 ramp ways come out lower (table below). This is a rule, not a survey. The 30 mph advisory at exit 21 was not
  matched to a way (the OpenStreetMap server is not reachable from the build machine).
- **San Pedro connector** (w148356688): its tightest radius is 178 m, which allows 47 mph, so it keeps 45 mph.
- **The loops** that close the model (w9000000...) are not real roads and keep 65 mph.
- Who gives way at a merge is still read from a compile with the old speeds, so no right of way moved.
- Start places follow the roads' long-run load, which depends on speed: a seed starts from different places than on net-03.

Lane-kilometres by limit: 65 mph 77.8 (60 of them loops), 55 mph 15.0, 45 mph 10.2, 40 mph 2.4, 35 mph 2.3, 30 mph 1.9, 25 mph 1.9.

## Before and after (1,000 cars, seed 1, 30 minutes, measured from minute 10, baseline-v4)

| Arm | Map | Goals | Goal time s | Delay s | Collisions | Missed exits | L/100 km | Lane drop /h (queued) | n104 through | n104 exit | San Pedro | I-110 NB funnel |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all human | net-03 | 1655 | 301 | 121 | 0 | 303 | 8.15 | 1413 (0.65) | 1173 (0.92) | 630 (0.92) | 1386 (0.90) | 2232 (0.00) |
| all human | net-04 | 1517 | 318 | 131 | 0 | 247 | 8.16 | 1353 (0.71) | 1341 (0.97) | 573 (0.97) | 1308 (0.73) | 2226 (0.00) |
| AV off, 80% | net-03 | 1769 | 290 | 109 | 0 | 267 | 7.87 | 1524 (0.66) | 1152 (0.89) | 603 (0.89) | 1338 (0.92) | 2394 (0.00) |
| AV off, 80% | net-04 | 1630 | 295 | 107 | 0 | 230 | 7.77 | 1467 (0.70) | 1263 (0.81) | 531 (0.81) | 1428 (0.69) | 2316 (0.00) |
| hivemind, 80% | net-03 | 2165 | 266 | 86 | 0 | 101 | 7.75 | 1569 (0.63) | 756 (0.00) | 804 (0.00) | 1641 (0.73) | 3036 (0.00) |
| hivemind, 80% | net-04 | 2062 | 263 | 76 | 0 | 92 | 7.56 | 1530 (0.63) | 1026 (0.00) | 780 (0.00) | 1419 (0.75) | 3288 (0.00) |

Goals fall 5 to 8% because cars are slower on a third of the real roads; delay against each map's own free-flow time is
+8% (all human), -2% (AV off) and -12% (hivemind). Cars under 5 m/s at a time, whole network: 333 to 342 (all human), 202 to
162 (hivemind). Queued share at the five counters moves by under 0.1 except San Pedro, which falls (0.90 to 0.73, all human).
New or longer queues, all human only: the I-10 West ramp w24850113 (0 to 8 standing cars) and the loop before n104
(w9000000001, 4 to 23). Nothing of the kind in the hivemind arm. One seed: differences of a few percent are noise.

## Ramp limits

| Way | Name | Lanes | Length m | Tightest radius m | Limit mph |
|---|---|---|---|---|---|
| w1007348266 | I 10 East | 1 | 192 | 69 | 25 |
| w1020818512 | I 110 North;CA 110 North | 2 | 81 | 40 | 25 |
| w1021935648 | I 10 West | 2 | 78 | 58 | 25 |
| w148356702 | motorway_link | 2 | 265 | 59 | 25 |
| w148356718 | motorway_link | 1 | 320 | 71 | 25 |
| w148356775 | Washington Boulevard | 2 | 149 | 65 | 25 |
| w25448214 | I 110 South | 1 | 61 | 21 | 25 |
| w25448217 | I 110 South | 1 | 61 | 41 | 25 |
| w27767423 | motorway_link | 1 | 58 | 63 | 25 |
| w386112880 | I 10 West | 1 | 148 | 53 | 25 |
| w113403563 | I 10 East | 1 | 109 | 76 | 30 |
| w119882426 | motorway_link | 2 | 64 | 81 | 30 |
| w148356685 | motorway_link | 2 | 672 | 89 | 30 |
| w386112912 | CA 110 North | 1 | 156 | 79 | 30 |
| w399273685 | motorway_link | 2 | 151 | 79 | 30 |
| w148356684 | CA 110 North | 2 | 516 | 101 | 35 |
| w148356719 | motorway_link | 1 | 179 | 119 | 35 |
| w148356743 | I 10 | 1 | 264 | 102 | 35 |
| w148356776 | I 110 South | 1 | 273 | 114 | 35 |
| w25448202 | motorway_link | 1 | 55 | 107 | 35 |
| w25448293 | I 10 East | 2 | 77 | 103 | 35 |
| w27767404 | motorway_link | 2 | 195 | 98 | 35 |
| w674641353 | motorway_link | 1 | 120 | 116 | 35 |
| w11988242700 | motorway_link | 2 | 64 | 137 | 40 |
| w148356733 | Adams Boulevard | 2 | 202 | 131 | 40 |
| w148356783 | motorway_link | 1 | 289 | 135 | 40 |
| w27767422 | Convention Center;Pico Boulevard | 1 | 249 | 133 | 40 |
| w27767428 | motorway_link | 3 | 125 | 128 | 40 |
| w386112881 | I 10 West | 3 | 289 | 144 | 40 |
| w783516709 | I 10 East | 1 | 202 | 154 | 40 |
| w783516710 | I 10 West | 1 | 186 | 144 | 40 |
