#include "doctest.h"

#include "flight.h"

// a planned trip through a seeded city, the way the eval sets one up
static Flight fly_trip(uint32_t seed, Conditions how, bool box_on_path = false) {
  Trip t = make_trip(seed);
  std::vector<Box> grown;
  for (const Box& b : t.boxes) grown.push_back(grow(b, kMargin));
  auto path = smooth(astar(city_grid(t.boxes), t.start, t.goal), grown);
  REQUIRE(path.size() >= 2);
  if (box_on_path) {
    // a 2 m cube in the middle of the first leg that nobody tells the drone about
    Vec3 mid = (path[0] + path[1]) * 0.5;
    how.unknown = {{mid - Vec3{1, 1, 1}, mid + Vec3{1, 1, 1}}};
  }
  return fly(path, t.goal, t.boxes, how, seed + 30000);
}

TEST_CASE("flight: gets around a box it wasn't told about, and hits it when no lidar returns come back") {
  Flight sees = fly_trip(0, {}, true);
  CHECK(!sees.crashed);
  CHECK(sees.end_error < ARRIVED_M);
  CHECK(sees.replans > 0);
  Conditions blind;
  blind.drop = 1;
  Flight f = fly_trip(0, blind, true);
  CHECK(f.crashed);
  CHECK(f.hit == Hit::unknown);
  CHECK(f.replans == 0);
  // a lidar that only sees 1 m is as good as blind at 5 m/s
  Conditions near;
  near.range = 1;
  CHECK(fly_trip(0, near, true).hit == Hit::unknown);
}

TEST_CASE("flight: a weak rotor and extra weight reach the physics") {
  // half the thrust gone on one rotor can't be balanced
  Conditions weak;
  weak.weak = 0.5;
  CHECK(fly_trip(0, weak).end_error > ARRIVED_M);
  // 1.2 kg extra is more than all four rotors can lift flat out (24 N against 26.7 N)
  Conditions heavy;
  heavy.payload = 1.2;
  CHECK(fly_trip(0, heavy).end_error > ARRIVED_M);
}

// the two flights from results/limits.md that were lost because a failed replan pinned the drone to where it was
TEST_CASE("flight: a replan that finds no way at speed brakes instead of sliding past where it was told to stop") {
  // seed 6 with 1.5x the data sheet's lidar noise: used to slide 1.8 m past its hold and swing back into a building
  Conditions noisy;
  noisy.noise.lidar = 0.045;
  Flight f = fly_trip(6, noisy);
  CHECK(!f.crashed);
  CHECK(f.end_error < ARRIVED_M);
  // seed 96 in 8 m/s of wind: used to end 1.13 m from its goal
  Conditions windy;
  windy.breeze = 8;
  CHECK(fly_trip(96, windy).end_error < ARRIVED_M);
}
