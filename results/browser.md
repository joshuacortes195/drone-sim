# Browser results (phase 3)

Measured 2026-10-15 on the Vite dev server with agent-browser driving a headed Chrome.

## How

- machine: Intel Core i5-8259U @ 2.30GHz, 8 GB RAM, Intel Iris Plus Graphics 655 (WebGL through ANGLE Metal), macOS 15.7.7, 60 Hz display
- browser: Chrome 155 (agent-browser 0.39.1, `--headed`), viewport 1200 × 610 at device pixel ratio 2
- wasm: emcc 6.0.12, CMake Release (`-O3 -DNDEBUG`), single thread, no SIMD, double precision, 16 MB fixed memory
- page: three.js with antialiasing, 8 placeholder boxes, the drone flying the 25 m square demo loop at 8 m altitude on the chase camera
- loop: fixed 1 ms physics step called one step at a time from JavaScript, accumulator, 8 ms physics budget per frame, frames over 0.1 s counted as 0.1 s, render interpolation between the last two states
- the page isn't cross origin isolated (no threads needed), so Chrome rounds `performance.now()` coarsely. That's why the per step cost below comes from one big batch instead of the per frame readout

## Frame rate and physics rate

The readout in the corner averages over half a second. I sampled it every 500 ms for 30 s on the chase camera, twice. Run A was the commit before the review fixes (same loop, arrival check with `Math.hypot`), with only this page open. Run B was the final code, while another project's GPU heavy page was open in a second browser on the same machine. The map view wasn't measured.

| | run A (58 windows) min / median / max | run B (59 windows) min / median / max |
|---|---|---|
| frames per second | 60 / 60 / 60 | 52 / 60 / 60 |
| physics steps per second | 999 / 1000 / 1002 | 998 / 1000 / 1002 |
| physics time per frame (ms, coarse timer) | 0.02 / 0.04 / 0.09 | 0.01 / 0.03 / 0.05 |

60 fps is the display's refresh rate (the readout rounds to whole frames). In run A every window read 60. In run B one window dropped to 52, with the other page sharing the GPU. Either way the physics kept real time: a median of 1000 steps of 1 ms each per second. No console errors or page errors on a fresh load. (Rebuilding the wasm while the dev server is open does throw a few errors: Vite reloads the page while Emscripten is part way through rewriting `drone.js` and `drone.wasm`, so for a moment they don't match. A reload after the build fixes it.)

## Cost of one step in the browser

Two ways, each timed over 100,000 steps of 1 ms (controller plus RK4 physics) from hovering at 10 m with a target 22.4 m away, in the page on the final code:

- batch: one `advance(100000)` call, the pure wasm cost
- loop: the way the page actually runs it, one `advance(1)` call per step plus the arrival check and the `performance.now()` budget check

| run | batch µs per step | loop µs per step |
|---|---|---|
| 1 | 0.646 | 0.929 |
| 2 | 0.642 | 0.905 |
| 3 | 0.630 | 0.903 |
| 4 | 0.624 | 0.885 |
| 5 | 0.661 | 0.917 |

An earlier batch run on the same wasm gave 0.661 to 0.680 µs. Calling in one step at a time costs about 40% more than the batch, so the page spends a bit under 1 ms of CPU per real second on physics, well under the 8 ms per frame budget. The per frame readout (median 0.03 to 0.04 ms, so 1.8 to 2.4 ms per second) reads higher than that, but it comes from the coarse timer and I don't trust it at this size. Natively the two parts were measured separately: 308 to 394 ns per RK4 step (`results/physics.md`) and 268 to 300 ns per `control()` call (`results/control.md`).

## Download size

From `npm run build`:

| file | size | gzip |
|---|---|---|
| `drone.wasm` | 19.89 kB | 10.52 kB |
| page js (three.js plus my code) | 564.21 kB | 142.66 kB |
| `index.html` | 0.87 kB | 0.53 kB |

That was phase 3. From `npm run build` on 2026-11-04 (phase 7, Vite 8, my Mac), with the lidar, estimator, wind, planner, React panel and the graphics pass in:

| file | size | gzip |
|---|---|---|
| `drone.wasm` | 71.27 kB | 36.71 kB |
| page js (three.js, React and my code) | 818.06 kB | 223.47 kB |
| `index.html` (the styles are inline) | 4.58 kB | 1.74 kB |

Vite warns about the js being over 500 kB. I tried putting three.js and React in their own files: three.js alone came out at 572.29 kB (144.64 kB gzip), so it still warned and the total didn't shrink, and I left it as one file.

## Phase 5b page: flying on the estimate with the lidar (my PC)

Checked 2026-10-18 on my PC, rerun 2026-10-19 after the review fixes (the cube now drops in once the drone is moving, the plot averages each 0.1 s), same PC (AMD Ryzen 7 3700X, 16 GB RAM, Windows 10 Home 19045), headless Chrome 155 driven by Playwright, the Vite dev server, wasm from emcc 6.0.12. Not comparable with the Mac numbers above.

Each physics step now also runs the IMU and the estimator, with GPS and magnetometer every 100 steps and a full lidar turn (2,880 rays) plus the replan check every 100 steps.

| | value |
|---|---|
| console errors on a fresh load and 62 s of flying | none |
| frame rate (readout every 2.5 s, 24 readings) | 180 fps every reading, probably the display's refresh rate, not checked |
| physics steps per second | 999 to 1001 every reading |
| physics per frame (performance.now, coarse at this size) | 0.08 to 0.18 ms |
| replans in 62 s | 3, all in the first 4.5 s (the cube dropped on the first leg, its front then its side). Before the fix it was 1, at step 50 with the drone still on the pad |
| wasm vs native plans on the 200 queries from `plan_report` | 200 of 200 same waypoint count, path lengths identical |

The worst replan runs inside one physics step, so it holds up that frame. Natively the worst one in `results/lidar.md` is 143 ms on a quiet machine, and the review saw 164 ms in wasm with other work running.

On a 390 x 844 phone viewport (Playwright, same build) there are no console errors, the map view now fits 60 m across the narrow side, the plot title stays put while hovering, and the panel and the readout don't overlap. The readout wraps to two lines.

## Phase 6b page: the graphics pass (my Mac)

Measured 2026-11-04 after the graphics pass (physical sky with image based lighting, a 4096 x 4096 sun shadow map over the city, painted ground and facades, the detailed quad with spinning props).

- Machine: Intel Mac, i5-8259U with Intel Iris Plus Graphics 655 (ANGLE on Metal), 8 GB, macOS 15.7.7
- Browser: Chrome 155 from agent-browser 0.39.1, headed, 1400 x 850 window at a device pixel ratio of 1, only this tab open
- Page: the Vite dev server, wasm built with emcc 6.0.12 (Release), seed 1, the default waypoint route, rtk gps, no wind
- How: 20 readings of the page's own readout 2.5 s apart in the chase view, then 20 in the map view. Each reading covers the last half second

| | chase view | map view |
|---|---|---|
| frame rate | 60 fps in all 20 | 60 fps in all 20 |
| physics steps per second | 983 to 1002, median 1000 | 980 to 1002, median 1000 |
| physics time per frame | 0.41 to 0.99 ms, median 0.60 | 0.43 to 1.09 ms, median 0.56 |

60 fps is this display's refresh rate, so the frame rate is capped there and I can't tell how much headroom is left. The physics kept real time. Two pages rendering at once on this GPU (the desktop page and a phone sized one) dropped to 10 fps and 280 steps/s, so measure with one tab. A phone sized window (390 x 844 at a pixel ratio of 3, so 2 after the page's cap, and a 2048 shadow map) also read 60 fps in 3 readings, alone, in Chrome's device emulation on this Mac, not on a real phone.

## Checks after the landing work (my Mac)

Done 2026-11-06 on the same Mac and browser as the 6b section (Chrome 155 from agent-browser 0.39.1, headed), the Vite dev server, wasm from `a24cbe7` (emcc 6.0.12, Release), seed 1, rtk gps, no wind, one tab.

- Goal tapped on a wall in the chase view: I flew the drone down a street with a tapped goal, then tapped the facade of the building at the end of it. It planned on the first try, flew there and said "holding at your goal", hovering in front of the wall. This is the 1.5 m step out from a wall, which the scripted checks never covered because they only tap in the map view
- Frame rate by window, 2 to 4 readings each, chase view, flying the route:

| window | what the page picked | frame rate |
|---|---|---|
| 1280 x 800, pixel ratio 1 | desktop: ratio 1, 4096 shadow map | 60 fps in all 4 |
| 1200 x 610, pixel ratio 2 | phone (short side under 700 px): ratio 2, 2048 shadow map | 37, 43, 39, 41 fps |
| 390 x 844, pixel ratio 3 (iPhone 14 emulation) | phone: ratio 2, 2048 shadow map | 60 fps in every reading |

The page decides it's on a phone from the window's short side when it loads, so a short laptop window on a retina screen gets the phone's pixel ratio of 2 instead of the desktop cap of 1.5, which is about 1.8 times the pixels. That's the slow row. Physics kept real time in all of them (999 to 1001 steps/s).

- Phone viewport (iPhone 14 emulation, not a real phone): the panel starts folded, go home climbed, flew back and said "landed on the home pad" at 0.1 m, a tapped goal took off from the pad and held, no console errors on a fresh load
- Bug found and fixed: with the bottom sheet open on a phone, the error plot sat on top of it and hid the gusts slider and the everyday gps toggle, so you couldn't tap them. The open sheet now sits above the plot (`z-index` in `web/index.html`). After the fix the gps toggle switches from a tap and the folded layout is unchanged

## New scenery, before and after (my Mac)

Measured 2026-12-23 on the Intel Mac (Core i5-8259U, Iris Plus 655), Chrome in a 1280 x 720 window at pixel ratio 1, dev server, chase view on the waypoint route, frame rate from the page's readout about 8 s after loading. The old build (3306f71) and the new one took turns, two rounds each.

| build | round 1 | round 2 |
|---|---|---|
| before | 13 fps | 14 fps |
| after, on its lowest quality level or on the way there | 25 fps | 25 fps |

The Mac was running slow in that sitting. Earlier the same night the old build read 31 to 34 fps and the new one 52, so only compare numbers from the same sitting. The new build is faster because the page now turns down the corner shading, the edge samples and how often the shadows redraw when it can't hold 40 fps. With everything on, the new scenery read 21 fps against the old build's 34. I haven't measured a real phone.
