#pragma once

// one whole flight through a seeded city with everything on: plan, estimator, lidar, replanning, controller, physics.
// batch_eval flies it in normal conditions, stress_eval makes the conditions worse until it fails
#include "controller.h"
#include "estimator.h"
#include "lidar.h"
#include "map.h"
#include "planner.h"
#include "quad.h"
#include "route.h"
#include "wind.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

// milliseconds since t
inline double ms_since(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}

// the settings every flight shares, printed with the results
const double CRUISE = 5, ACCEL = 3, DT = 0.001;
// a flight gets this long in all, then it counts as out of time
const double TIME_LIMIT_S = 120;
// success means ending this close to the goal, with no crash, inside the time limit
const double ARRIVED_M = 1;

// a seeded city and a random start and goal at least 20 m apart in free space. a different random stream from
// plan_report and lidar_report, so these are new trips
struct Trip {
  std::vector<Box> boxes;
  Vec3 start, goal;
};
inline Trip make_trip(uint32_t seed) {
  Trip t;
  t.boxes = city(seed);
  Grid g = city_grid(t.boxes);
  std::mt19937 rng(seed + 20000);
  auto spot = [&] {
    while (true) {
      int i = rng() % g.nx, j = rng() % g.ny, k = rng() % g.nz;
      if (!g.blocked(i, j, k)) return g.center(i, j, k);
    }
  };
  t.start = spot(), t.goal = spot();
  while (norm(t.goal - t.start) < 20) t.goal = spot();
  return t;
}

// what the flight has to put up with. left alone it's calm air and the normal drone
struct Conditions {
  double breeze = 0, gusts = 0;  // m/s, from the west and on every axis
  Noise noise = rtk();           // the filter is told the same numbers, like a real gps reports its accuracy
  double range = Lidar{}.range;  // m, how far the lidar sees
  double drop = 0;               // share of lidar returns that never come back
  std::vector<Box> unknown;      // real boxes the drone isn't told about
  double payload = 0;            // kg bolted on at the center of mass. the controller knows about it
  double weak = 0;               // share of its thrust one rotor has lost. nobody tells the controller
  int weak_rotor = 0;
};

// what the drone touched, if anything
enum class Hit { none, ground, building, unknown };

// what happened on one flight
struct Flight {
  bool crashed = false, timed_out = false, stuck = false;
  double end_error = 0, track_rms = 0, est_rms = 0, seconds = 0;
  // the most the drone tipped from level on the whole flight, degrees
  double max_tilt = 0;
  // how far from the goal it was when a replan found no path, and how long before the path's end that was
  double stuck_dist = 0, stuck_early_s = 0;
  int replans = 0;
  // times it found a way on after having given up
  int recovered = 0;
  std::vector<double> replan_ms;
  // what it hit, and how wrong the estimate and how far off its path it was at the very end
  Hit hit = Hit::none;
  double end_est = 0, end_track = 0;
  // map cells the lidar blocked where there's no box it wasn't told about: a known wall misread as something new
  int false_cells = 0;
  // seconds it was over 0.5 m off its path sideways while the controller spent all the thrust on height and had
  // nothing left to push it back with
  double coast_s = 0;
};

// flies a planned path to goal through the city on the estimate with the lidar on, in these conditions.
// with a log it prints a line every 0.1 s, for looking at one flight closely
inline Flight fly(std::vector<Vec3> path, Vec3 goal, const std::vector<Box>& boxes, const Conditions& how,
                  unsigned seed, std::FILE* log = nullptr) {
  // the real drone, and the one the controller thinks it's flying. the only thing it isn't told is a weak rotor
  QuadParams P;
  P.mass += how.payload;
  Controller c;
  QuadState s;
  s.p = path[0];
  double yaw = follow(path, 0, CRUISE, ACCEL).yaw;
  s.q = axis_angle({0, 0, 1}, yaw);
  // starts at hover speed, or flat out if it's too heavy to hover
  double w = std::min(std::sqrt(P.mass * 9.81 / (4 * P.k_f)), P.max_rotor_speed);
  s.rotor = {w, w, w, w};

  // what the drone knows: the city grid and the grown buildings. the real world also has the unknown boxes
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  std::vector<Box> world = boxes;
  world.insert(world.end(), how.unknown.begin(), how.unknown.end());

  // sensors and the estimator, the gyro calibrated for 1 s first like the page, and the wind starting calm
  const Noise& n = how.noise;
  Sensors sn = make_sensors(n, seed);
  Estimator est = make_estimator(s, n);
  Vec3 gsum;
  for (int i = 0; i < 1000; i++) gsum = gsum + read_imu(sn, P, s, DT).gyro;
  est.gyro_bias = gsum * DT;
  // the gust stream gets its own seed range, well away from every trip's sensor seed
  Wind wnd = make_wind({how.breeze, 0, 0}, how.gusts, seed + 10000);
  // which lidar returns get lost comes from its own stream too, so the other sensors see the same noise either way
  std::mt19937 lost(seed + 50000);
  Lidar L;
  L.range = how.range;

  Flight f;
  double track_sum = 0, est_sum = 0;
  // when the current path started, and when to stop: its flight time plus 3 s to settle
  int start_i = 0, end_i = int(std::lround((path_time(path, CRUISE, ACCEL) + 3) / DT));
  const int limit_i = int(std::lround(TIME_LIMIT_S / DT));
  // steps actually flown, for the rms and the flight time
  int done = 0;
  // how fast it was going at the last replan, the path brakes from it first
  Vec3 v0;
  for (int i = 1; i <= end_i; i++) {
    if (i > limit_i) {
      f.timed_out = true;
      break;
    }
    double t = (i - start_i) * DT;
    // the wind this step, felt by the imu and the physics alike
    Vec3 air = wind_step(wnd, DT);
    // imu every step, gps and magnetometer at 10 Hz
    predict(est, read_imu(sn, P, s, DT, air), DT);
    if (i % 100 == 0) {
      gps(est, read_gps(sn, s));
      mag(est, read_mag(sn, s));
    }
    QuadState e = estimate(est);

    // lidar at 10 Hz, half a period off the gps, and a replan when new cells cut the path (core/lidar.cpp's rule)
    if (i % 100 == 50) {
      size_t known = grown.size();
      std::vector<Vec3> hits = scan(L, sn, s, e, world);
      // loses a random share of the returns, like dark or shiny walls do
      if (how.drop > 0)
        hits.erase(std::remove_if(hits.begin(), hits.end(), [&](Vec3) { return lost() / 4294967296.0 < how.drop; }),
                   hits.end());
      bool added = add_hits(g, grown, hits, boxes, e.p);
      // a new cell that isn't on one of the unknown boxes (give or take half a cell) is a false one
      for (size_t k = known; k < grown.size(); k++) {
        Vec3 m = (grown[k].lo + grown[k].hi) * 0.5;
        bool real = false;
        for (const Box& b : how.unknown) real = real || segment_hits(m, m, grow(b, kVoxel));
        f.false_cells += !real;
      }
      auto t0 = std::chrono::steady_clock::now();
      // the new path brakes from the speed it's going instead of stopping dead
      Vec3 v = e.v;
      // once it has given up it tries again every second
      bool retry = i % 1000 == 50;
      if ((added || retry) && react(path, g, grown, boxes.size(), known, e.p, goal, v, retry)) {
        f.replan_ms.push_back(ms_since(t0));
        f.replans++;
        // a way on after giving up
        f.recovered += f.stuck;
        f.stuck = gave_up(path, g, goal);
        if (f.stuck) {
          // nowhere to go: it brakes to a hold, note where that happened
          f.stuck_dist = norm(e.p - goal);
          f.stuck_early_s = std::max(0.0, (end_i - i) * DT - 3);
        }
        yaw = heading(e.q);
        start_i = i;
        v0 = v;
        end_i = i + int(std::lround((path_time(path, CRUISE, ACCEL, v0) + 3) / DT));
        t = 0;
        if (log) std::fprintf(log, "%7.2f  replan %d: %zu points, %zu new cells\n", i * DT, f.replans, path.size(), grown.size() - known);
      }
    }

    Setpoint sp = follow(path, t, CRUISE, ACCEL, yaw, v0);
    Rotors cmd = control(c, P, e, sp, DT);
    // a weak rotor turns slower than it's told, thrust goes with speed squared
    if (how.weak > 0) cmd[how.weak_rotor] = std::min(cmd[how.weak_rotor], P.max_rotor_speed) * std::sqrt(1 - how.weak);
    s = step(P, s, cmd, DT, air);
    done++;
    // off to the side, thrust maxed out on height, and next to no sideways push asked for
    double top = c.g.thrust_max * 4 * P.k_f * P.max_rotor_speed * P.max_rotor_speed;
    if (std::hypot(s.p.x - sp.pos.x, s.p.y - sp.pos.y) > 0.5 && c.force_sp.z > 0.99 * top &&
        std::hypot(c.force_sp.x, c.force_sp.y) < 0.15 * top)
      f.coast_s += DT;
    // how far the real drone is from where it was told to be, and from where it thinks it is
    f.end_track = norm(s.p - sp.pos);
    f.end_est = norm(e.p - s.p);
    track_sum += norm(s.p - sp.pos) * norm(s.p - sp.pos);
    est_sum += norm(e.p - s.p) * norm(e.p - s.p);
    // how far it's tipped from level right now
    double tilt = std::acos(std::clamp(rotate(s.q, {0, 0, 1}).z, -1.0, 1.0)) * 180 / 3.14159265358979;
    f.max_tilt = std::max(f.max_tilt, tilt);
    if (log && i % 100 == 0)
      std::fprintf(log, "%7.2f  at %6.2f %6.2f %6.2f  told %6.2f %6.2f %6.2f  %4.1f m/s  tilt %5.1f  off path %5.2f  estimate off %5.2f  rotors %3.0f %3.0f %3.0f %3.0f\n",
                   i * DT, s.p.x, s.p.y, s.p.z, sp.pos.x, sp.pos.y, sp.pos.z, norm(s.v), tilt, f.end_track, f.end_est,
                   s.rotor[0], s.rotor[1], s.rotor[2], s.rotor[3]);
    // a crash ends the flight, like the page
    if (crashed(s.p, world)) {
      f.crashed = true;
      // works out what it touched
      f.hit = s.p.z < kReach ? Hit::ground : crashed(s.p, boxes) ? Hit::building : Hit::unknown;
      break;
    }
  }
  int steps = std::max(1, done);
  f.seconds = steps * DT;
  f.track_rms = std::sqrt(track_sum / steps);
  f.est_rms = std::sqrt(est_sum / steps);
  f.end_error = norm(s.p - goal);
  return f;
}
