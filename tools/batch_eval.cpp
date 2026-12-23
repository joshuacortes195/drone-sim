// flies the whole stack over many seeded cities for results/eval.md: plan, fly on the rtk estimate with the lidar on,
// replan when it sees something, in calm air and in wind. prints success rate, planning time, path length against a
// straight line, tracking error and estimation error
#include "flight.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

// prints the median, 95th percentile and worst of a list
static void summary(const char* name, std::vector<double> v) {
  if (v.empty()) return;
  std::sort(v.begin(), v.end());
  std::printf("  %-36s median %8.3f   p95 %8.3f   max %8.3f   (n = %zu)\n", name, v[v.size() / 2],
              v[std::min(v.size() - 1, v.size() * 95 / 100)], v.back(), v.size());
}

// total length of a path
static double length(const std::vector<Vec3>& path) {
  double L = 0;
  for (size_t i = 1; i < path.size(); i++) L += norm(path[i] - path[i - 1]);
  return L;
}

// the windy runs: a breeze from the west plus gusts, the middle of the wind_report grid
const double BREEZE = 4, GUSTS = 1.5;

// everything recorded for one wind setting
struct Tally {
  int flights = 0, success = 0, crashed = 0, missed = 0, timed_out = 0, stuck = 0;
  std::vector<double> track, est, end, seconds, replans, replan_ms;
  std::vector<unsigned> failed_seeds;
  // seed, distance to the goal and seconds before the path's end, for each replan that found no path
  std::vector<std::array<double, 3>> stuck_at;
  // the crashes, kept out of the error stats so a crash doesn't read as a big tracking or goal error
  std::vector<double> crash_end;
  // which seed gave the worst tracking, the worst miss of the goal and the most tilt, so they can be flown again alone
  double worst_track = -1, worst_end = -1, worst_tilt = -1;
  unsigned worst_track_seed = 0, worst_end_seed = 0, worst_tilt_seed = 0;
  std::vector<double> tilt;
};

// adds one flight to the tally
static void count(Tally& t, const Flight& f, unsigned seed) {
  t.flights++;
  bool ok = !f.crashed && !f.timed_out && f.end_error < ARRIVED_M;
  if (ok) t.success++;
  else t.failed_seeds.push_back(seed);
  if (f.crashed) t.crashed++;
  else if (f.timed_out) t.timed_out++;
  else if (f.end_error >= ARRIVED_M) t.missed++;
  if (f.stuck) {
    t.stuck++;
    t.stuck_at.push_back({double(seed), f.stuck_dist, f.stuck_early_s});
  }
  if (f.crashed) {
    t.crash_end.push_back(f.end_error);
    return;
  }
  // keeps track of the worst flights
  if (f.track_rms > t.worst_track) t.worst_track = f.track_rms, t.worst_track_seed = seed;
  if (f.end_error > t.worst_end) t.worst_end = f.end_error, t.worst_end_seed = seed;
  if (f.max_tilt > t.worst_tilt) t.worst_tilt = f.max_tilt, t.worst_tilt_seed = seed;
  t.tilt.push_back(f.max_tilt);
  t.track.push_back(f.track_rms);
  t.est.push_back(f.est_rms);
  t.end.push_back(f.end_error);
  t.seconds.push_back(f.seconds);
  t.replans.push_back(f.replans);
  t.replan_ms.insert(t.replan_ms.end(), f.replan_ms.begin(), f.replan_ms.end());
}

// prints one wind setting's results
static void report(const char* name, const Tally& t) {
  std::printf("\n%s: %d flights, success %d (%.1f%%), crashed %d, out of time %d, ended over %.0f m from the goal %d, "
              "a replan found no path %d\n",
              name, t.flights, t.success, 100.0 * t.success / std::max(1, t.flights), t.crashed, t.timed_out,
              ARRIVED_M, t.missed, t.stuck);
  for (unsigned s : t.failed_seeds) std::printf("  failed on seed %u\n", s);
  for (double d : t.crash_end) std::printf("  a crash ended %.3f m from the goal\n", d);
  for (auto& s : t.stuck_at)
    std::printf("  no path on seed %.0f, %.2f m from the goal, %.2f s before the path's end\n", s[0], s[1], s[2]);
  std::printf("  the stats below leave out crashed flights. tracking error includes the 3 s hold at the goal\n");
  summary("tracking error, rms per flight (m)", t.track);
  summary("estimation error, rms per flight (m)", t.est);
  summary("off the goal at the end (m)", t.end);
  summary("flight time (s)", t.seconds);
  summary("replans per flight", t.replans);
  summary("replan: a* + smooth (ms)", t.replan_ms);
  summary("peak tilt per flight (deg)", t.tilt);
  if (!t.tilt.empty())
    std::printf("  worst flights: tracking on seed %u, off the goal on seed %u, tilt on seed %u\n", t.worst_track_seed,
                t.worst_end_seed, t.worst_tilt_seed);
}

int main(int argc, char** argv) {
  // how many seeded cities to fly, 500 unless told otherwise
  const int seeds = argc > 1 ? std::atoi(argv[1]) : 500;
  // the first seed, so one trip can be flown again on its own: batch_eval 1 962
  const int first = argc > 2 ? std::atoi(argv[2]) : 0;
  auto run_start = std::chrono::steady_clock::now();
  int no_path = 0;
  std::vector<double> plan_ms, ratio, straight;
  Tally calm, windy;
  Conditions windy_air;
  windy_air.breeze = BREEZE;
  windy_air.gusts = GUSTS;

  for (uint32_t seed = uint32_t(first); seed < uint32_t(first + seeds); seed++) {
    // a seeded city and a random start and goal at least 20 m apart in free space
    Trip trip = make_trip(seed);
    const std::vector<Box>& boxes = trip.boxes;
    const Vec3 a = trip.start, b = trip.goal;
    Grid g = city_grid(boxes);

    // plans once and times it, a planning failure counts against the success rate in both winds
    std::vector<Box> grown;
    for (const Box& box : boxes) grown.push_back(grow(box, kMargin));
    auto t0 = std::chrono::steady_clock::now();
    auto path = smooth(astar(g, a, b), grown);
    plan_ms.push_back(ms_since(t0));
    if (path.empty()) {
      no_path++;
      calm.flights++;
      windy.flights++;
      calm.failed_seeds.push_back(seed);
      windy.failed_seeds.push_back(seed);
      continue;
    }
    ratio.push_back(length(path) / norm(b - a));
    straight.push_back(norm(b - a));

    // the same trip and sensor noise, once in calm air and once in the wind
    count(calm, fly(path, b, boxes, {}, seed + 30000), seed);
    count(windy, fly(path, b, boxes, windy_air, seed + 30000), seed);
  }

  std::printf("%d seeded cities (seeds %d to %d), one random trip each, start and goal in free space at least 20 m apart\n",
              seeds, first, first + seeds - 1);
  std::printf("rtk estimate, lidar on with replanning, %.0f m/s cruise, %.0f m/s^2 ramps, %.0f ms physics, "
              "success = within %.0f m of the goal, no crash, inside %.0f s\n",
              CRUISE, ACCEL, DT * 1000, ARRIVED_M, TIME_LIMIT_S);
  std::printf("windy = %.1f m/s breeze from the west plus %.2f m/s gusts\n", BREEZE, GUSTS);
  std::printf("\nplanning: no path found %d of %d\n", no_path, seeds);
  summary("plan: a* + smooth (ms)", plan_ms);
  summary("path length / straight line", ratio);
  summary("straight line distance (m)", straight);
  report("calm", calm);
  report("windy", windy);
  std::printf("\nwhole run took %.1f s\n", ms_since(run_start) / 1000);
}
