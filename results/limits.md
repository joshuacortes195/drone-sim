# Where it breaks

`results/eval.md` has the drone reaching its goal on 1000 of 1000 trips, calm and in one wind. A perfect score mostly says the test was easy, so this makes the same flights harder one thing at a time until they fail, then stacks a few. Nothing in the drone was changed to make these numbers better.

Measured 2026-12-23 on my Intel Mac with `tools/stress_eval.cpp`.

## The short version

- **Its own lidar is too heavy for it.** A real VLP-16 weighs about 830 g and I never added that to the drone's mass. With it on board 0 of 200 flights get there and 171 end up on the ground. It copes with about 0.4 kg
- **It needs to see about 4 m ahead at 5 m/s.** With the lidar cut to 4 m it gets around an unknown box on 86.5% of flights, at 3 m on 21.5%
- **It's blind above and below.** With every setting normal, 1 flight of 200 still hit its one unknown box (seed 97). It was climbing steeply and the box was above what the lidar can see
- **Slightly worse lidar noise makes it give up.** At 4.5 cm of noise instead of 3 cm, 9 of 200 flights stop before the goal because the drone takes a wall it knows for something new
- **With an everyday GPS it reaches the goal on 34% of flights.** The success bar is 1 m and that GPS is off by more than that, so most of those are misses, not crashes (12 of 200 hit something)
- **The wind numbers are too good.** It holds up to 20 m/s, past gale force, but only because the model has no drag on the body. Don't read that as what a real one would do
- It never lost control in 16,800 flights. The most it tipped was 44.6°, with half the thrust gone on one rotor

## How

- machine: Intel Mac, Core i5-8259U @ 2.30GHz (4 cores, 8 threads), 8 GB RAM, macOS 15.7.7
- build: Apple clang 17.0.0, CMake Release build (`-O3 -DNDEBUG`), C++17, double precision, commit 6f38626
- run it: `./build/stress_eval 200 3 results/limits.csv flights.csv`. That's 200 trips, 3 threads, one line per level and one line per flight. It took 1976 s on a Mac that was busy with other work. `python3 tools/limits_chart.py` draws the chart from `results/limits.csv`
- flights: the ones from `results/eval.md`, same code (`tools/flight.h`, moved out of `batch_eval`, which still prints the same flight numbers), same trips for seeds 0 to 199, same sensor and gust seeds. 84 levels of 200 flights, 16,800 in all. Every level flies the same 200 trips, so the levels can be compared
- error bars: 95% Wilson intervals. 200 flights with no failure still only means the real rate is probably above 98.1%
- success is the same as in the eval: no crash, inside 120 s, and the real drone within 1 m of the goal at the end
- the clock: nothing in a flight looks at real time. The time limit, the sensors and the end of a flight all count 1 ms steps, and the planner has no time budget. The first run shared the Mac with a lot of other work, so I ran all 16,800 again on an idle one with 4 threads. Every line of both files came out the same, byte for byte, and that run took 724 s

Each failed flight gets one cause, the first of these that fits:

| cause | what it means |
|---|---|
| lost control | tipped past 60° at some point. The controller never asks for more than 35°. It never happened |
| lost | at the end the drone was over 0.43 m from where it thought it was. That's all the room a planned path leaves past the drone's reach |
| gave up | a replan found no way through, so it held where it was, away from the goal |
| unknown box, building, ground | what it hit |
| out of time | past 120 s. It never happened |
| missed the goal | still flying, but over 1 m from the goal at the end |

"Coasting" counts the failed flights that spent at least 0.2 s over 0.5 m off their path with all the thrust going into height and next to none pushing sideways. Problem 2 below explains it.

## One thing at a time

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../docs/images/limits-dark.svg">
  <img alt="Eight small charts of the share of flights that reach the goal as wind, gusts, GPS error, lidar noise, lidar range, unknown boxes, extra weight and rotor damage get worse" src="../docs/images/limits-light.svg">
</picture>

### Steady wind

| steady wind, m/s | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 8 | 99.5% (199) | 97.2 to 99.9% | gave up 1 | 0 |
| 16 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 20 | 98.5% (197) | 95.7 to 99.5% | building 3 | 0 |
| 25 | 96.5% (193) | 93.0 to 98.3% | gave up 1, building 6 | 0 |
| 30 | 85.0% (170) | 79.4 to 89.3% | gave up 1, building 29 | 0 |
| 40 | 45.5% (91) | 38.8 to 52.4% | building 61, missed the goal 48 | 0 |
| 50 | 0.0% (0) | 0.0 to 1.9% | building 90, missed the goal 110 | 0 |

17.2 m/s is where the Beaufort scale starts calling it a gale and 32.7 m/s is a hurricane, so the lower half of this table is past anything a small drone would be flown in. The wind only reaches this drone through its rotors (see `docs/plan.md`). There's no drag on the body or the arms, so a real one would run out sooner and I can't say how much sooner.

The failures fit what I work out from the controller's settings. The part of it that learns a steady push stops at 2 m/s², which the rotor drag reaches at about 14 m/s of wind. Past that it hangs downwind of where it should be, about 0.9 m at 30 m/s, and the planner only leaves 0.43 m. At 50 m/s holding still would take more than the 35° tilt limit, so it gets blown away.

### Gusts

| gusts, m/s | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 3 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 6 | 99.0% (198) | 96.4 to 99.7% | building 2 | 0 |
| 8 | 98.0% (196) | 95.0 to 99.2% | building 4 | 0 |
| 10 | 95.0% (190) | 91.0 to 97.3% | building 9, missed the goal 1 | 0 |
| 12 | 89.5% (179) | 84.5 to 93.0% | building 16, missed the goal 5 | 0 |
| 15 | 76.0% (152) | 69.6 to 81.4% | gave up 1, building 28, missed the goal 19 | 1 |
| 20 | 47.0% (94) | 40.2 to 53.9% | gave up 1, building 53, missed the goal 52 | 0 |

This is the spread of the gusts on each axis, up and down included, with a 2 s time constant I picked. 1.5 m/s is what the eval flies. The bottom rows have big gusts with no steady wind under them, so read them as shaking the drone, not as weather.

### GPS error

| GPS error, m | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0.0093 (RTK) | 100.0% (200) | 98.1 to 100.0% |  |  |
| 0.05 | 99.0% (198) | 96.4 to 99.7% | gave up 2 | 0 |
| 0.1 | 98.0% (196) | 95.0 to 99.2% | gave up 4 | 0 |
| 0.2 | 97.5% (195) | 94.3 to 98.9% | gave up 5 | 0 |
| 0.4 | 92.0% (184) | 87.4 to 95.0% | gave up 16 | 4 |
| 0.8 | 80.5% (161) | 74.5 to 85.4% | lost 26, gave up 13 | 14 |
| 1.5 | 47.0% (94) | 40.2 to 53.9% | lost 96, gave up 9, missed the goal 1 | 77 |
| 2.12 | 34.0% (68) | 27.8 to 40.8% | lost 131, missed the goal 1 | 116 |

Up and down is twice the number shown, except for RTK. The filter is told how noisy the GPS is. 0.0093 m is the ZED-F9P with RTK and 2.12 m is the everyday NEO-M8N, both worked out from their data sheets, so this table runs from one real part to the other. The levels in between aren't a part I looked up.

Up to 0.4 m nearly every failure is giving up: the hits land where the drone thinks they are, so a shifted estimate turns known walls into new ones. Past that the estimate itself is the problem.

### Lidar noise

| range noise, m | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0.03 (data sheet) | 100.0% (200) | 98.1 to 100.0% |  |  |
| 0.045 | 95.5% (191) | 91.7 to 97.6% | gave up 9 | 1 |
| 0.06 | 91.0% (182) | 86.2 to 94.2% | gave up 18 | 2 |
| 0.1 | 89.0% (178) | 83.9 to 92.6% | gave up 22 | 2 |
| 0.15 | 85.0% (170) | 79.4 to 89.3% | gave up 30 | 1 |
| 0.2 | 85.0% (170) | 79.4 to 89.3% | gave up 30 | 2 |
| 0.3 | 78.5% (157) | 72.3 to 83.6% | gave up 43 | 8 |
| 1 | 52.0% (104) | 45.1 to 58.8% | gave up 96 | 58 |

The data sheet says up to 3 cm, typically, so every row under the first is past the sensor's own number. All the failures are giving up. Whether a hit belongs to a known wall is decided with a tolerance of 0.1 m plus 0.03 m per meter of distance, which I set for 3 cm of noise. Hits outside it become new obstacles, and a goal close to a wall gets blocked first. That's also why it levels off: goals out in the open stay reachable.

The false walls are there at normal settings too. 8 of the 200 normal flights had at least one, and since those flights have no unknown boxes, all 9 of their replans were for something that wasn't there.

### Lidar returns that never come back

One unknown box is on the path in every flight here and in the next table.

| returns lost | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0% | 99.5% (199) | 97.2 to 99.9% | unknown box 1 | 0 |
| 90% | 98.5% (197) | 95.7 to 99.5% | unknown box 3 | 0 |
| 98% | 95.0% (190) | 91.0 to 97.3% | unknown box 10 | 0 |
| 99% | 93.5% (187) | 89.2 to 96.2% | unknown box 13 | 2 |
| 100% | 0.0% (0) | 0.0 to 1.9% | unknown box 200 | 0 |

Losing nine in ten returns at random costs very little, since one hit is enough to block a cell and there are 2,880 rays a turn. Real dropouts aren't random, they take out a whole dark or shiny surface at once. The 100% row is what that does.

### Lidar range

| range, m | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 100 (data sheet) | 99.5% (199) | 97.2 to 99.9% | unknown box 1 | 0 |
| 6 | 96.5% (193) | 93.0 to 98.3% | unknown box 7 | 0 |
| 5 | 95.5% (191) | 91.7 to 97.6% | unknown box 9 | 1 |
| 4 | 86.5% (173) | 81.1 to 90.5% | unknown box 27 | 10 |
| 3 | 21.5% (43) | 16.4 to 27.7% | unknown box 157 | 4 |
| 2 | 4.0% (8) | 2.0 to 7.7% | unknown box 192 | 0 |
| 1 | 0.0% (0) | 0.0 to 1.9% | unknown box 200 | 0 |

Everything here is far below the real sensor's 100 m. It stands in for a box that shows up late: stepping out from a corner, or too dark to see from further away. It lines up with the stopping distance: 2.5 m to brake from 5 m/s at 5 m/s², up to 0.5 m flown before the next lidar turn, and 0.36 m of drone.

### Unknown boxes

| boxes | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 1 | 99.5% (199) | 97.2 to 99.9% | unknown box 1 | 0 |
| 2 | 98.0% (196) | 95.0 to 99.2% | gave up 1, unknown box 3 | 0 |
| 4 | 97.5% (195) | 94.3 to 98.9% | unknown box 5 | 1 |
| 8 | 97.5% (195) | 94.3 to 98.9% | gave up 1, unknown box 4 | 0 |
| 16 | 98.0% (196) | 95.0 to 99.2% | gave up 1, unknown box 3 | 0 |
| 32 | 99.5% (199) | 97.2 to 99.9% | unknown box 1 | 0 |

2 m cubes on the planned path, the first in the middle of the longest leg and the rest up to 1 m off the path. More of them doesn't make it harder: they're all on the old path, so once it leaves that path it's past most of them. This doesn't test a cluttered space. Every trip still had a way through with all the boxes known, so none of the failures were impossible trips.

### Extra weight

| extra weight, kg | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 0.2 | 100.0% (200) | 98.1 to 100.0% |  |  |
| 0.3 | 99.0% (198) | 96.4 to 99.7% | building 2 | 1 |
| 0.4 | 96.0% (192) | 92.3 to 98.0% | building 8 | 7 |
| 0.5 | 75.5% (151) | 69.1 to 80.9% | building 23, missed the goal 26 | 49 |
| 0.6 | 24.0% (48) | 18.6 to 30.4% | building 52, ground 7, missed the goal 93 | 152 |
| 0.7 | 0.0% (0) | 0.0 to 1.9% | building 33, ground 57, missed the goal 110 | 199 |
| 0.83 | 0.0% (0) | 0.0 to 1.9% | building 29, ground 171 | 200 |

The weight sits at the center of mass and the controller is told about it, which is the kind version. The rotors can make 24.0 N and the controller uses at most 90% of that, so 0.68 kg is where it can't hold itself up any more. The first 0.4 kg costs little, after that there's no thrust left for steering.

### One weak rotor

| thrust lost | made it, of 200 | 95% interval | why the rest failed | coasting |
|---|---|---|---|---|
| 0% | 100.0% (200) | 98.1 to 100.0% |  |  |
| 20% | 100.0% (200) | 98.1 to 100.0% |  |  |
| 30% | 99.5% (199) | 97.2 to 99.9% | building 1 | 0 |
| 35% | 98.5% (197) | 95.7 to 99.5% | building 3 | 2 |
| 40% | 84.0% (168) | 78.3 to 88.4% | building 28, missed the goal 4 | 30 |
| 45% | 39.0% (78) | 32.5 to 45.9% | building 70, ground 6, missed the goal 46 | 122 |
| 50% | 1.0% (2) | 0.3 to 3.6% | building 108, ground 38, missed the goal 52 | 197 |

The rotor turns slower than it's told and the controller doesn't know. Each seed gets a different rotor. In a hover each rotor uses 62% of its thrust, so one that has lost 38% has nothing left over, and that's where it falls off. A chipped prop is well inside what it can take, a dead motor isn't.

## Together

Wind here is the eval's mix scaled up, 1.5 m/s of gusts for every 4 m/s of steady wind. Each extra is something the drone gets through on at least 97% of flights by itself. "All of it" is one unknown box, 0.1 m of GPS error, 0.2 kg and 90% of the lidar returns lost.

| wind + gusts, m/s | wind alone | + one unknown box | + 0.2 m GPS error | + 0.3 kg | all of it |
|---|---|---|---|---|---|
| 0 + 0 | 100.0% (98 to 100) | 99.5% (97 to 100) | 97.5% (94 to 99) | 99.0% (96 to 100) | 97.0% (94 to 99) |
| 4 + 1.5 | 100.0% (98 to 100) | 99.5% (97 to 100) | 96.5% (93 to 98) | 99.0% (96 to 100) | 96.5% (93 to 98) |
| 8 + 3 | 100.0% (98 to 100) | 99.0% (96 to 100) | 93.5% (89 to 96) | 98.5% (96 to 99) | 95.5% (92 to 98) |
| 12 + 4.5 | 100.0% (98 to 100) | 99.0% (96 to 100) | 95.5% (92 to 98) | 95.0% (91 to 97) | 89.0% (84 to 93) |
| 16 + 6 | 98.5% (96 to 99) | 96.0% (92 to 98) | 95.0% (91 to 97) | 90.5% (86 to 94) | 88.5% (83 to 92) |
| 20 + 7.5 | 92.5% (88 to 95) | 88.5% (83 to 92) | 86.5% (81 to 91) | 83.0% (77 to 88) | 77.0% (71 to 82) |

Up to 8 m/s of wind the combinations cost a few percent. At 20 m/s the wind alone fails 7.5% of flights and all of it together 23%. The extra weight looks like the worst single thing to add, though the error bars overlap. It would fit, since wind and weight both use up the same spare thrust.

## What goes wrong

I flew failed seeds again with `./build/stress_eval one <sweep> <level> <seed>`, which prints the flight every 0.1 s. These are the patterns. I haven't fixed any of them, and I only read the causes off the traces and the code, I haven't proved them by changing something and flying again.

**1. A drone that gives up while it's moving is told to stop on the spot.** (Fixed since, see `results/replan-fix.md`. Everything in this file is from before that.) `./build/stress_eval one lidar_noise 0.045 6`. This one is a bug. A normal replan brakes from the drone's speed, but when there's no path at all `replan()` throws the speed away and the hold is pinned to where the drone was at that moment. Seed 6 was doing 3.5 m/s, slid 1.8 m past the hold, swung back and hit a building. It also never tries to plan again, even though the wall that blocked it wasn't real. The same thing in 8 m/s of wind (`one breeze 8 96`) ends 1.13 m from the goal, and that's the only failure at that level.

**2. When it wants to climb it stops steering.** `./build/stress_eval one boxes 4 11` or `one payload 0.4 7`. The outer loop gives height first call on the thrust and sideways gets what's left. A climb speed that's off by about 1.1 m/s already asks for all of it, so nothing is left and the drone flies level, straight on, at whatever speed it had. Seed 11 dodges a box by going over it, stops braking to climb, and coasts into the next box. With 0.4 kg on board seed 7 comes out of a descent, can't slow down sideways and drifts 3 m off its path into a building. 608 of the 611 flights lost to extra weight had this in them, 351 of the 356 lost to a weak rotor, and none of the 350 lost to steady wind.

**3. It can't see up or down.** `./build/stress_eval one boxes 1 97`. The VLP-16 looks 15° up and 15° down. On a climb of about 50° the box sits above that, so the first hit came 0.3 s before the crash. Seeds 124 and 193 with two boxes went the same way. `results/lidar.md` flew 200 other trips past one box and none of them hit it, so this didn't show up there.

**4. In strong wind it hangs downwind of its path.** `./build/stress_eval one breeze 30 0`. It rides 0.8 to 1.3 m off its path, downwind, and touches a building the path cleared.

## What this doesn't tell you

- 200 trips per level finds a failure that happens a few times in a hundred. It won't find one in a thousand. The eval had its only crash at 1 in 1000 before I fixed it
- weather on the body of the drone, ground effect, batteries, a dead motor, vibration, a GPS that drifts instead of jittering, a compass that's off, a slow computer and anything that moves are all missing, and each one would make a real drone worse
- the wind only blows from the west
- each thing was raised on its own scale, so the charts can't be used to say which one matters most
- all of this ran natively, not in the browser
