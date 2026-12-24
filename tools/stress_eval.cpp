// finds where the drone breaks, for results/limits.md. takes the batch_eval flights and makes one thing worse at a time
// (wind, gusts, gps noise, lidar noise, lost lidar returns, unknown boxes, extra weight, a weak rotor), then a few
// together. every level flies the same seeded cities and trips, so the levels can be compared
#include "flight.h"

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <thread>

// why a flight failed, worked out from what was going on when it ended. first one that fits wins
enum Cause { OK, NO_PLAN, LOST_CONTROL, BAD_ESTIMATE, GAVE_UP, HIT_UNKNOWN, HIT_BUILDING, HIT_GROUND, TIMED_OUT, MISSED, CAUSES };
static const char* kCause[CAUSES] = {"ok",           "no_plan",    "lost_control", "bad_estimate", "gave_up",
                                     "hit_unknown_box", "hit_building", "hit_ground", "out_of_time",  "missed_goal"};

// tipped further than this and it's out of control. the controller never asks for more than 35, and the worst of the
// 2000 flights in results/eval.md got to 35.6
const double LOST_TILT = 60;
// what a planned path leaves between the drone's reach and a wall. an estimate that's off by more than this can fly it
// into something while it thinks it's right on its path
const double SLACK = kMargin - kReach;

static Cause cause_of(const Flight& f) {
  if (!f.crashed && !f.timed_out && f.end_error < ARRIVED_M) return OK;
  if (f.max_tilt > LOST_TILT) return LOST_CONTROL;
  if (f.end_est > SLACK) return BAD_ESTIMATE;
  // a replan found no way through, so it was told to hold where it was and never tried again. sometimes it was going
  // too fast for that and hit something, but the missing path is what did it
  if (f.stuck && (!f.crashed || f.stuck_dist > ARRIVED_M)) return GAVE_UP;
  if (f.hit == Hit::unknown) return HIT_UNKNOWN;
  if (f.hit == Hit::building) return HIT_BUILDING;
  if (f.hit == Hit::ground) return HIT_GROUND;
  if (f.timed_out) return TIMED_OUT;
  return MISSED;
}

// one trip and its first plan, shared by every level
struct Planned {
  Trip trip;
  std::vector<Vec3> path;
};

// 2 m cubes on the planned path that the drone isn't told about. the first floats on the middle of the longest leg like
// lidar_report, the rest are spread along the path at random, up to 1 m off it. the first n are the same at every level.
// none sits within 3 m of the start or 2.5 m of the goal, so it can always take off and the goal itself stays open
static std::vector<Box> boxes_in_the_way(const Planned& t, int n, uint32_t seed) {
  std::mt19937 rng(seed + 40000);
  auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (rng() / 4294967296.0); };
  double total = 0, best = 0;
  Vec3 mid;
  for (size_t i = 1; i < t.path.size(); i++) {
    double L = norm(t.path[i] - t.path[i - 1]);
    total += L;
    if (L > best) best = L, mid = (t.path[i] + t.path[i - 1]) * 0.5;
  }
  // how far a point is from a cube's center, counted the way a cube is shaped
  auto apart = [](Vec3 a, Vec3 b) { return std::max({std::abs(a.x - b.x), std::abs(a.y - b.y), std::abs(a.z - b.z)}); };
  std::vector<Box> out;
  for (int tries = 0; int(out.size()) < n && tries < 1000; tries++) {
    Vec3 c = mid;
    if (tries > 0) {
      // a random spot along the path, nudged off it
      double d = uniform(0, total);
      size_t i = 1;
      while (i + 1 < t.path.size() && d > norm(t.path[i] - t.path[i - 1])) d -= norm(t.path[i] - t.path[i - 1]), i++;
      Vec3 leg = t.path[i] - t.path[i - 1];
      double x = uniform(-1, 1), y = uniform(-1, 1), z = uniform(-1, 1);
      c = t.path[i - 1] + leg * (d / std::max(norm(leg), 1e-9)) + Vec3{x, y, z};
    }
    if (apart(c, t.path[0]) < 3 || apart(c, t.trip.goal) < 2.5) continue;
    out.push_back({c - Vec3{1, 1, 1}, c + Vec3{1, 1, 1}});
  }
  return out;
}

// what one flight at one level needs to be set up
struct Setup {
  Conditions how;
  const Planned* t;
  uint32_t seed;
  void wind(double v) { how.breeze = v, how.gusts = 1.5 / 4 * v; }
  void boxes(int n) { how.unknown = boxes_in_the_way(*t, n, seed); }
  // gps noise in meters across, twice that up and down like the everyday gps (px4's rule, see core/sensors.h)
  void gps(double xy) { how.noise.gps_xy = xy, how.noise.gps_z = 2 * xy; }
};

// one thing to make worse: its levels and how to apply one
struct Sweep {
  const char *name, *unit;
  std::vector<double> levels;
  std::function<void(Setup&, double)> set;
};

static const std::vector<double> kWind = {4, 8, 12, 16, 20};
static const std::vector<Sweep> kSweeps = {
    // nothing changed, the calm flights from results/eval.md. it's the starting point of every sweep, so the others skip it
    {"normal", "", {0}, [](Setup&, double) {}},
    {"breeze", "m/s", {8, 16, 20, 25, 30, 40, 50}, [](Setup& s, double v) { s.how.breeze = v; }},
    {"gusts", "m/s", {3, 6, 8, 10, 12, 15, 20}, [](Setup& s, double v) { s.how.gusts = v; }},
    // the last level is the everyday gps, the neo-m8n
    {"gps", "m", {0.05, 0.1, 0.2, 0.4, 0.8, 1.5, 2.12}, [](Setup& s, double v) { s.gps(v); }},
    {"lidar_noise", "m", {0.045, 0.06, 0.1, 0.15, 0.2, 0.3, 1}, [](Setup& s, double v) { s.how.noise.lidar = v; }},
    // losing returns or range only matters with something to find, so these all have one unknown box on the path,
    // and boxes at 1 is their starting point
    {"lidar_drop", "share lost", {0.9, 0.98, 0.99, 1}, [](Setup& s, double v) { s.boxes(1); s.how.drop = v; }},
    {"lidar_range", "m", {6, 5, 4, 3, 2, 1}, [](Setup& s, double v) { s.boxes(1); s.how.range = v; }},
    {"boxes", "boxes", {1, 2, 4, 8, 16, 32}, [](Setup& s, double v) { s.boxes(int(v)); }},
    {"payload", "kg", {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.83}, [](Setup& s, double v) { s.how.payload = v; }},
    // a different rotor on each seed, so all four get their turn
    {"weak_rotor", "share of thrust lost", {0.2, 0.3, 0.35, 0.4, 0.45, 0.5}, [](Setup& s, double v) { s.how.weak = v; s.how.weak_rotor = s.seed % 4; }},
    // the combinations. wind here is the eval's mix scaled up, 1.5 m/s of gusts for every 4 m/s of breeze, first on its
    // own and then with something else that the drone gets through fine in calm air
    {"wind", "m/s", kWind, [](Setup& s, double v) { s.wind(v); }},
    {"wind_box", "m/s", kWind, [](Setup& s, double v) { s.wind(v); s.boxes(1); }},
    {"wind_gps", "m/s", kWind, [](Setup& s, double v) { s.wind(v); s.gps(0.2); }},
    {"wind_payload", "m/s", kWind, [](Setup& s, double v) { s.wind(v); s.how.payload = 0.3; }},
    {"wind_all", "m/s", {0, 4, 8, 12, 16, 20}, [](Setup& s, double v) { s.wind(v); s.boxes(1); s.gps(0.1); s.how.payload = 0.2; s.how.drop = 0.9; }},
};

// 95% wilson interval for k out of n, stays sensible at 0 and 100%
static void wilson(int k, int n, double& lo, double& hi) {
  double z = 1.959964, p = double(k) / n, d = 1 + z * z / n;
  double mid = (p + z * z / (2 * n)) / d, half = z * std::sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / d;
  lo = std::max(0.0, mid - half), hi = std::min(1.0, mid + half);
}

// runs job(0) to job(n - 1) on a few threads
static void parallel(int n, int threads, const std::function<void(int)>& job) {
  std::atomic<int> next{0};
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; t++)
    pool.emplace_back([&] {
      for (int i; (i = next++) < n;) job(i);
    });
  for (std::thread& t : pool) t.join();
}

static Planned plan_trip(uint32_t seed) {
  Planned t;
  t.trip = make_trip(seed);
  std::vector<Box> grown;
  for (const Box& b : t.trip.boxes) grown.push_back(grow(b, kMargin));
  t.path = smooth(astar(city_grid(t.trip.boxes), t.trip.start, t.trip.goal), grown);
  return t;
}

// with every box on the map from the start, is there a way at all? if not, giving up is the right answer
static bool possible(const Setup& s) {
  std::vector<Box> all = s.t->trip.boxes;
  all.insert(all.end(), s.how.unknown.begin(), s.how.unknown.end());
  return !astar(city_grid(all), s.t->trip.start, s.t->trip.goal).empty();
}

static Setup make_setup(const Sweep& w, double level, const Planned& t, uint32_t seed) {
  Setup s{{}, &t, seed};
  w.set(s, level);
  return s;
}

static Flight fly_setup(const Setup& s, std::FILE* log = nullptr) {
  // the same sensor and gust seeds as batch_eval
  return fly(s.t->path, s.t->trip.goal, s.t->trip.boxes, s.how, s.seed + 30000, log);
}

int main(int argc, char** argv) {
  // stress_eval <seeds> <threads> <summary.csv> <flights.csv> [sweep names...]
  // stress_eval one <sweep> <level> <seed> prints one flight every 0.1 s
  if (argc == 5 && !std::strcmp(argv[1], "one")) {
    for (const Sweep& w : kSweeps)
      if (w.name == std::string(argv[2])) {
        uint32_t seed = uint32_t(std::atoi(argv[4]));
        Planned t = plan_trip(seed);
        Setup s = make_setup(w, std::atof(argv[3]), t, seed);
        std::printf("goal %.2f %.2f %.2f, a way there with everything known: %s\n", t.trip.goal.x, t.trip.goal.y, t.trip.goal.z, possible(s) ? "yes" : "no");
        for (Vec3 p : t.path) std::printf("  path %.2f %.2f %.2f\n", p.x, p.y, p.z);
        for (const Box& b : s.how.unknown) std::printf("  unknown box centered on %.2f %.2f %.2f\n", b.lo.x + 1, b.lo.y + 1, b.lo.z + 1);
        Flight f = fly_setup(s, stdout);
        std::printf("%s after %.2f s, %.2f m from the goal, %d replans, %d false cells, coasted %.2f s, most tilt %.1f deg\n", kCause[cause_of(f)], f.seconds, f.end_error, f.replans, f.false_cells, f.coast_s, f.max_tilt);
        return 0;
      }
    std::printf("no sweep called %s\n", argv[2]);
    return 1;
  }
  if (argc < 5) {
    std::printf("usage: stress_eval <seeds> <threads> <summary.csv> <flights.csv> [sweeps]\n"
                "       stress_eval one <sweep> <level> <seed>\n");
    return 1;
  }
  const int seeds = std::atoi(argv[1]), threads = std::max(1, std::atoi(argv[2]));
  auto start = std::chrono::steady_clock::now();
  std::FILE *sum = std::fopen(argv[3], "w"), *all = std::fopen(argv[4], "w");
  if (!sum || !all) {
    std::printf("can't write the csv files\n");
    return 1;
  }

  // the trips, planned once
  std::vector<Planned> trips(seeds);
  parallel(seeds, threads, [&](int i) { trips[i] = plan_trip(uint32_t(i)); });

  std::fprintf(sum, "sweep,level,unit,flights,success,low95,high95,impossible");
  for (int c = 1; c < CAUSES; c++) std::fprintf(sum, ",%s", kCause[c]);
  std::fprintf(sum, ",failed_coasting,flights_with_false_cells,median_track_rms_m,median_replans\n");
  std::fprintf(all, "sweep,level,seed,result,possible,hit,seconds,end_error_m,end_est_m,end_track_m,est_rms_m,track_rms_m,max_tilt_deg,replans,false_cells,coast_s,gave_up_at_m,went_on\n");

  for (const Sweep& w : kSweeps) {
    // only the ones asked for, or all of them
    bool wanted = argc == 5;
    for (int i = 5; i < argc; i++) wanted = wanted || w.name == std::string(argv[i]);
    if (!wanted) continue;
    std::printf("\n%s (%s)\n", w.name, w.unit);
    for (double level : w.levels) {
      std::vector<Flight> f(seeds);
      std::vector<char> can(seeds, 1);
      parallel(seeds, threads, [&](int i) {
        if (trips[i].path.empty()) return;
        Setup s = make_setup(w, level, trips[i], uint32_t(i));
        f[i] = fly_setup(s);
        if (!s.how.unknown.empty()) can[i] = possible(s);
      });
      // counts them up by cause
      int n[CAUSES] = {}, impossible = 0, coasting = 0, fooled = 0;
      std::vector<double> track, replans;
      std::string some[CAUSES];
      for (int i = 0; i < seeds; i++) {
        Cause c = trips[i].path.empty() ? NO_PLAN : cause_of(f[i]);
        n[c]++;
        // failed flights that spent at least 0.2 s with no thrust left to steer, and flights that saw walls that aren't there
        coasting += c != OK && f[i].coast_s >= 0.2;
        fooled += f[i].false_cells > 0;
        impossible += !can[i];
        // the first few seeds of each kind of failure, to fly again alone
        if (n[c] <= 5) some[c] += " " + std::to_string(i);
        track.push_back(f[i].track_rms), replans.push_back(f[i].replans);
        static const char* kHit[] = {"none", "ground", "building", "unknown_box"};
        std::fprintf(all, "%s,%g,%d,%s,%d,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%d,%d,%.2f,%s,%d\n", w.name, level, i, kCause[c], can[i],
                     kHit[int(f[i].hit)], f[i].seconds, f[i].end_error, f[i].end_est, f[i].end_track, f[i].est_rms,
                     f[i].track_rms, f[i].max_tilt, f[i].replans, f[i].false_cells, f[i].coast_s,
                     f[i].stuck ? std::to_string(f[i].stuck_dist).c_str() : "", f[i].recovered);
      }
      double lo, hi;
      wilson(n[OK], seeds, lo, hi);
      std::sort(track.begin(), track.end()), std::sort(replans.begin(), replans.end());
      std::fprintf(sum, "%s,%g,%s,%d,%d,%.4f,%.4f,%d", w.name, level, w.unit, seeds, n[OK], lo, hi, impossible);
      for (int c = 1; c < CAUSES; c++) std::fprintf(sum, ",%d", n[c]);
      std::fprintf(sum, ",%d,%d,%.3f,%.0f\n", coasting, fooled, track[seeds / 2], replans[seeds / 2]);
      std::printf("  %6g  %3d of %d  %5.1f%% (%.1f to %.1f)", level, n[OK], seeds, 100.0 * n[OK] / seeds, 100 * lo, 100 * hi);
      for (int c = 1; c < CAUSES; c++)
        if (n[c]) std::printf("  %s %d (seeds%s)", kCause[c], n[c], some[c].c_str());
      if (coasting) std::printf("  coasted %d", coasting);
      if (fooled) std::printf("  false cells on %d", fooled);
      if (impossible) std::printf("  no way there at all on %d", impossible);
      std::printf("  [%.0f s]\n", ms_since(start) / 1000);
      std::fflush(stdout), std::fflush(sum), std::fflush(all);
    }
  }
  std::fclose(sum), std::fclose(all);
  std::printf("\n%d threads, whole run took %.0f s\n", threads, ms_since(start) / 1000);
}
