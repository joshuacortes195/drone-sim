# When there's no way through

`results/limits.md` found a bug: when a replan finds no path, the drone was told to stop on the spot, however fast it was going. It slid on past that spot, sometimes into a wall, and it never tried to plan again. This is the fix, and the same flights before and after it. Nothing else in the drone changed.

Measured 2026-12-23 on my Intel Mac (Core i5-8259U @ 2.30GHz, 8 GB RAM, macOS 15.7.7, Apple clang 17.0.0, Release build). Before is commit 6f38626, after is commit 7ab7b83.

## The short version

- The two flights that showed the bug, seed 6 with 4.5 cm of lidar noise and seed 96 in 8 m/s of wind, both reach their goal now
- Over the 16,800 stress flights it's 13,677 that arrive, up from 13,601. 90 flights gained, 14 lost. 30 levels got better, 6 got worse by one flight each, 48 are the same
- The gain is where I'd expect it: noisy lidar and noisy GPS, where walls get misread and block the way. The rest barely moves
- The original 1000 trips are still 1000 of 1000 in both winds
- On 1000 trips I'd never flown before, calm went from 1000 to 999. The fix lost seed 1448. So on ordinary flights it gains nothing and it can cost one
- Trying again turned out to be almost useless. Only 3 flights of 16,800 found a way after giving up, and none of those reached the goal, because the map never forgets a wall it misread

## What it does now

`react()` in `core/lidar.cpp`, called by the page and all the tools:

1. No path: brake straight ahead at 5 m/s², the same braking leg a normal replan gets, and hold where that ends
2. If that's inside the planner's 0.79 m margin of a building on its map, move over to the closest spot that isn't
3. Try to plan again every second, and keep holding until that finds something

I wanted it to brake only along a line it knows is clear. On seed 6 there isn't one: the false wall is right in front of it. It flies through that space either way, and braking gets it stopped in 1.2 m where holding on the spot took 1.8 m, so it always brakes straight.

## The version I threw out

The first version (commit fcb0fe3) moved away from everything it had seen, new hits included. It gained 36 flights overall but lost seed 432 of the original 1000 in both winds: the drone was already at its goal, a false hit showed up next to it, and it backed off to 1.09 m away. Since the hits are the thing that's wrong in these flights, it now only backs away from buildings that were on the map from the start. I changed that once, then flew the 1000 new trips to check I hadn't just fitted it to the old ones.

What's left of that problem is seed 1448: the goal is right at the edge of the margin, 4 cm of drift put the drone over the line, and it backed off to 1.03 m. Of the 14 stress flights lost, 13 ended 1.01 to 1.83 m from the goal without touching anything, most of them this way, and one hit a building (seed 4, 4 m/s of wind with 0.2 m of GPS error).

## Ordinary flights

`./build/batch_eval 1000` and `./build/batch_eval 1000 1000`. Windy is 4 m/s with 1.5 m/s gusts.

| | before | after |
|---|---|---|
| the original trips, seeds 0 to 999, calm | 1000 of 1000 | 1000 of 1000 |
| the original trips, windy | 1000 of 1000 | 1000 of 1000 |
| new trips, seeds 1000 to 1999, calm | 1000 of 1000 | 999 of 1000 (seed 1448) |
| new trips, windy | 1000 of 1000 | 1000 of 1000 |
| furthest off the goal, original trips, calm / windy | 0.226 / 0.426 m | 0.362 / 0.945 m |

The last row got worse for the same reason: braking and stepping aside end a little further from the goal than stopping dead next to it. Typical flights are the same (median 0.078 m calm, 0.095 m windy).

## Every stress level

200 flights each, the same trips, so the seeds that changed are listed. Bold is a level that got worse. Run with `./build/stress_eval 200 4 limits.csv flights.csv`, and the numbers are in `results/limits-replan-fix.csv`. The ones from before are still in `results/limits.csv`.

16,103 of the 16,800 flights came out exactly the same.

| made worse | level | before | after | 95% interval, after | flights gained | flights lost |
|---|---|---|---|---|---|---|
| nothing changed |  | 200 | 200 | 98.1 to 100.0% |  |  |
| steady wind, m/s | 8 | 199 | 200 | 98.1 to 100.0% | 96 |  |
| steady wind, m/s | 16 | 200 | 200 | 98.1 to 100.0% |  |  |
| steady wind, m/s | 20 | 197 | 198 | 96.4 to 99.7% | 38 |  |
| steady wind, m/s | 25 | 193 | **192** | 92.3 to 98.0% |  | 107 |
| steady wind, m/s | 30 | 170 | 170 | 79.4 to 89.3% |  |  |
| steady wind, m/s | 40 | 91 | 91 | 38.7 to 52.4% |  |  |
| steady wind, m/s | 50 | 0 | 0 | 0.0 to 1.9% |  |  |
| gusts, m/s | 3 | 200 | 200 | 98.1 to 100.0% |  |  |
| gusts, m/s | 6 | 198 | 199 | 97.2 to 99.9% | 107 |  |
| gusts, m/s | 8 | 196 | 197 | 95.7 to 99.5% | 96 |  |
| gusts, m/s | 10 | 190 | 190 | 91.0 to 97.3% | 107 | 136 |
| gusts, m/s | 12 | 179 | 180 | 85.1 to 93.4% | 6 |  |
| gusts, m/s | 15 | 152 | 152 | 69.6 to 81.4% |  |  |
| gusts, m/s | 20 | 94 | 94 | 40.2 to 53.9% |  |  |
| GPS error, m | 0.05 | 198 | 199 | 97.2 to 99.9% | 153 |  |
| GPS error, m | 0.1 | 196 | 197 | 95.7 to 99.5% | 159 |  |
| GPS error, m | 0.2 | 195 | 196 | 95.0 to 99.2% | 96 |  |
| GPS error, m | 0.4 | 184 | 191 | 91.7 to 97.6% | 6, 21, 55, 136, 153, 159, 170 |  |
| GPS error, m | 0.8 | 161 | 167 | 77.7 to 88.0% | 4, 6, 88, 111, 153, 159 |  |
| GPS error, m | 1.5 | 94 | 95 | 40.7 to 54.4% | 88, 159 | 96 |
| GPS error, m | 2.12 | 68 | 69 | 28.3 to 41.3% | 106, 107 | 96 |
| lidar noise, m | 0.045 | 191 | 194 | 93.6 to 98.6% | 6, 55, 170 |  |
| lidar noise, m | 0.06 | 182 | 191 | 91.7 to 97.6% | 6, 8, 55, 102, 106, 107, 121, 136, 159 |  |
| lidar noise, m | 0.1 | 178 | 188 | 89.8 to 96.5% | 8, 21, 55, 79, 96, 102, 121, 123, 153, 159 |  |
| lidar noise, m | 0.15 | 170 | 175 | 82.2 to 91.4% | 23, 88, 113, 121, 123 |  |
| lidar noise, m | 0.2 | 170 | 175 | 82.2 to 91.4% | 60, 88, 111, 113, 121 |  |
| lidar noise, m | 0.3 | 157 | 159 | 73.4 to 84.5% | 111, 140 |  |
| lidar noise, m | 1 | 104 | 108 | 47.1 to 60.8% | 10, 85, 132, 139 |  |
| lidar returns lost | 90% | 197 | 197 | 95.7 to 99.5% |  |  |
| lidar returns lost | 98% | 190 | 190 | 91.0 to 97.3% |  |  |
| lidar returns lost | 99% | 187 | 187 | 89.2 to 96.2% |  |  |
| lidar returns lost | 100% | 0 | 0 | 0.0 to 1.9% |  |  |
| lidar range, m | 6 | 193 | 193 | 93.0 to 98.3% |  |  |
| lidar range, m | 5 | 191 | 191 | 91.7 to 97.6% |  |  |
| lidar range, m | 4 | 173 | 173 | 81.1 to 90.6% |  |  |
| lidar range, m | 3 | 43 | 43 | 16.4 to 27.7% |  |  |
| lidar range, m | 2 | 8 | 8 | 2.0 to 7.7% |  |  |
| lidar range, m | 1 | 0 | 0 | 0.0 to 1.9% |  |  |
| unknown boxes | 1 | 199 | 199 | 97.2 to 99.9% |  |  |
| unknown boxes | 2 | 196 | 196 | 95.0 to 99.2% |  |  |
| unknown boxes | 4 | 195 | 195 | 94.3 to 98.9% |  |  |
| unknown boxes | 8 | 195 | 195 | 94.3 to 98.9% |  |  |
| unknown boxes | 16 | 196 | 196 | 95.0 to 99.2% |  |  |
| unknown boxes | 32 | 199 | 199 | 97.2 to 99.9% |  |  |
| extra weight, kg | 0.2 | 200 | 200 | 98.1 to 100.0% |  |  |
| extra weight, kg | 0.3 | 198 | **197** | 95.7 to 99.5% |  | 107 |
| extra weight, kg | 0.4 | 192 | 192 | 92.3 to 98.0% |  |  |
| extra weight, kg | 0.5 | 151 | 151 | 69.1 to 80.9% |  |  |
| extra weight, kg | 0.6 | 48 | 48 | 18.6 to 30.4% |  |  |
| extra weight, kg | 0.7 | 0 | 0 | 0.0 to 1.9% |  |  |
| extra weight, kg | 0.83 | 0 | 0 | 0.0 to 1.9% |  |  |
| thrust lost on one rotor | 20% | 200 | **199** | 97.2 to 99.9% |  | 136 |
| thrust lost on one rotor | 30% | 199 | 199 | 97.2 to 99.9% |  |  |
| thrust lost on one rotor | 35% | 197 | 197 | 95.7 to 99.5% |  |  |
| thrust lost on one rotor | 40% | 168 | 168 | 78.3 to 88.4% |  |  |
| thrust lost on one rotor | 45% | 78 | 78 | 32.5 to 45.9% |  |  |
| thrust lost on one rotor | 50% | 2 | 2 | 0.3 to 3.6% |  |  |
| wind + gusts, m/s | 4 | 200 | 200 | 98.1 to 100.0% |  |  |
| wind + gusts, m/s | 8 | 200 | 200 | 98.1 to 100.0% |  |  |
| wind + gusts, m/s | 12 | 200 | 200 | 98.1 to 100.0% |  |  |
| wind + gusts, m/s | 16 | 197 | 198 | 96.4 to 99.7% | 107 |  |
| wind + gusts, m/s | 20 | 185 | 185 | 88.0 to 95.4% |  |  |
| wind + a box, m/s | 4 | 199 | 199 | 97.2 to 99.9% |  |  |
| wind + a box, m/s | 8 | 198 | 198 | 96.4 to 99.7% |  |  |
| wind + a box, m/s | 12 | 198 | **197** | 95.7 to 99.5% |  | 107 |
| wind + a box, m/s | 16 | 192 | 194 | 93.6 to 98.6% | 38, 96 |  |
| wind + a box, m/s | 20 | 177 | 177 | 83.3 to 92.2% |  |  |
| wind + 0.2 m GPS, m/s | 4 | 193 | 195 | 94.3 to 98.9% | 21, 102, 153 | 4 |
| wind + 0.2 m GPS, m/s | 8 | 187 | 191 | 91.7 to 97.6% | 6, 8, 106, 136 |  |
| wind + 0.2 m GPS, m/s | 12 | 191 | 195 | 94.3 to 98.9% | 21, 42, 96, 102 |  |
| wind + 0.2 m GPS, m/s | 16 | 190 | **189** | 90.4 to 96.9% | 96 | 107, 182 |
| wind + 0.2 m GPS, m/s | 20 | 173 | 174 | 81.6 to 91.0% | 21, 107 | 54 |
| wind + 0.3 kg, m/s | 4 | 198 | 198 | 96.4 to 99.7% |  |  |
| wind + 0.3 kg, m/s | 8 | 197 | **196** | 95.0 to 99.2% |  | 102 |
| wind + 0.3 kg, m/s | 12 | 190 | 190 | 91.0 to 97.3% |  |  |
| wind + 0.3 kg, m/s | 16 | 181 | 181 | 85.6 to 93.8% |  |  |
| wind + 0.3 kg, m/s | 20 | 166 | 166 | 77.2 to 87.6% |  |  |
| all of it, m/s | 0 | 194 | 196 | 95.0 to 99.2% | 21, 136 |  |
| all of it, m/s | 4 | 193 | 194 | 93.6 to 98.6% | 8 |  |
| all of it, m/s | 8 | 191 | 193 | 93.0 to 98.3% | 102, 170 |  |
| all of it, m/s | 12 | 178 | 179 | 84.5 to 93.0% | 55 |  |
| all of it, m/s | 16 | 177 | 177 | 83.3 to 92.2% | 153 | 136 |
| all of it, m/s | 20 | 154 | 155 | 71.2 to 82.7% | 102, 153 | 136 |

Four levels moved by more than luck would usually explain (an exact McNemar test on the flights that changed): lidar noise of 0.06 m (p = 0.004) and 0.1 m (p = 0.002), and GPS error of 0.4 m (p = 0.016) and 0.8 m (p = 0.031). With 84 levels a couple would dip under 0.05 by chance, so I'd only lean on the first two. None of the six that got worse is more than one flight.

## What's still wrong

- A wall it misread stays on the map for good. Forgetting cells that later turns see through is what would make trying again worth something
- The false walls themselves are still there (`results/limits.md`, "Lidar noise")
- It stops steering sideways when it wants to climb, can't see above a steep climb, and can't lift the real weight of its lidar. This didn't touch any of those
