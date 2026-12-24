#include "doctest.h"
#include "lidar.h"
#include "route.h"
#include "planner.h"

#include <algorithm>
#include <cmath>

TEST_CASE("ray_box: distance to the face it goes in through, misses, parallel, inside and out of range") {
  Box b{{2, -1, -1}, {4, 1, 1}};
  // straight down the x axis into the near face
  CHECK(std::abs(ray_box({0, 0, 0}, {1, 0, 0}, 100, b) - 2) < 1e-12);
  // 45 degrees up from below the box: crosses x = 2 at z = 0.5, so it goes in through the near face
  double s = std::sqrt(0.5);
  CHECK(std::abs(ray_box({0, 0, -1.5}, {s, 0, s}, 100, b) - 2 * std::sqrt(2.0)) < 1e-12);
  // 45 degrees up from further down: still under the box at x = 2, goes in through the bottom at x = 2.5
  CHECK(std::abs(ray_box({0, 0, -3.5}, {s, 0, s}, 100, b) - 2.5 * std::sqrt(2.0)) < 1e-12);
  CHECK(std::isinf(ray_box({0, 0, 0}, {-1, 0, 0}, 100, b)));  // pointing away
  CHECK(std::isinf(ray_box({0, 0, 2}, {1, 0, 0}, 100, b)));   // parallel, over the top
  CHECK(ray_box({3, 0, 0}, {1, 0, 0}, 100, b) == 0);          // starting inside
  CHECK(std::isinf(ray_box({0, 0, 0}, {1, 0, 0}, 1.5, b)));   // the face is past the range
  CHECK(std::abs(ray_box({0, 0, 0}, {1, 0, 0}, 2, b) - 2) < 1e-12);  // right at the range still counts
}

// a drone sitting level and facing east at p
static QuadState at(Vec3 p) {
  QuadState s{};
  s.p = p;
  s.q = {1, 0, 0, 0};
  return s;
}

TEST_CASE("scan: hits land on the nearest box in the vlp-16 pattern, a box hidden behind it gets none") {
  Lidar L;
  Sensors sn = make_sensors(quiet(), 1);
  QuadState s = at({0, 0, 5});
  // a wall 5 m ahead, 6 m wide and 10 m tall, and a smaller box hidden right behind it
  Box wall{{5, -3, 0}, {6, 3, 10}}, hidden{{8, -1, 0}, {9, 1, 10}};
  auto hits = scan(L, sn, s, s, {wall, hidden});
  // every hit is on the wall's near face, none on the hidden box
  for (Vec3 h : hits) CHECK(std::abs(h.x - 5) < 1e-9);
  // the face spans 5 tan(az) <= 3, so the 31 headings from -30 to +30 deg, times 16 beams
  CHECK(hits.size() == 31 * 16);
  // straight ahead the top beam is 15 deg up and the bottom one 15 deg down
  double top = -1, bottom = 1;
  for (Vec3 h : hits)
    if (std::abs(h.y) < 1e-9) top = std::max(top, h.z - 5), bottom = std::min(bottom, h.z - 5);
  CHECK(std::abs(top - 5 * std::tan(15 * 3.14159265358979323846 / 180)) < 1e-9);
  CHECK(std::abs(bottom + top) < 1e-9);
}

TEST_CASE("scan: ranges come from where the drone really is, hits get placed where it thinks it is") {
  Lidar L;
  Sensors sn = make_sensors(quiet(), 1);
  std::vector<Box> world = {{{5, -3, 0}, {6, 3, 10}}, {{-2, 4, 0}, {2, 6, 8}}};
  QuadState truth = at({0, 0, 5});
  // the estimate is 0.5 m off to the east and turned 90 deg to the left
  QuadState est = truth;
  est.p = {0.5, 0, 5};
  est.q = axis_angle({0, 0, 1}, 3.14159265358979323846 / 2);
  auto real = scan(L, sn, truth, truth, world);
  auto placed = scan(L, sn, truth, est, world);
  REQUIRE(real.size() == placed.size());
  REQUIRE(!real.empty());
  // each hit is the true one moved by the estimate's error: turned 90 deg about the drone, then shifted
  for (size_t i = 0; i < real.size(); i++) {
    Vec3 want = est.p + rotate(est.q, real[i] - truth.p);
    CHECK(norm(placed[i] - want) < 1e-9);
  }
}

TEST_CASE("scan: range noise has the vlp-16's 3 cm spread and no offset") {
  Lidar L;
  Sensors sn = make_sensors(Noise{}, 7);
  QuadState s = at({0, 0, 5});
  Box wall{{5, -3, 0}, {6, 3, 10}};
  // how far each hit is from the wall along its own ray
  double sum = 0, sum2 = 0;
  int n = 0;
  for (int scans = 0; scans < 10; scans++)
    for (Vec3 h : scan(L, sn, s, s, {wall})) {
      Vec3 d = h - s.p;
      double r = norm(d), r_true = 5 * r / d.x;
      sum += r - r_true;
      sum2 += (r - r_true) * (r - r_true);
      n++;
    }
  double mean = sum / n, sd = std::sqrt(sum2 / n - mean * mean);
  CHECK(n == 10 * 31 * 16);
  CHECK(std::abs(mean) < 0.003);
  CHECK(std::abs(sd - 0.03) < 0.003);
}

TEST_CASE("add_hits: known buildings add nothing, a dropped box gets blocked once") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Sensors sn = make_sensors(quiet(), 1);
  QuadState s = at({0.25, 0.25, 5.25});
  Lidar L;

  // only the city it already knows: nothing new
  auto before = g.occ;
  REQUIRE(!scan(L, sn, s, s, boxes).empty());
  CHECK(!add_hits(g, grown, scan(L, sn, s, s, boxes), boxes, s.p));
  CHECK(g.occ == before);
  CHECK(grown.size() == boxes.size());

  // a 2 m cube dropped 5 m east of the drone
  Box dropped{{4, -0.75, 4.25}, {6, 1.25, 6.25}};
  auto world = boxes;
  world.push_back(dropped);
  auto hits = scan(L, sn, s, s, world);
  CHECK(add_hits(g, grown, hits, boxes, s.p));
  CHECK(grown.size() > boxes.size());
  // the cell in front of the face it sees, half the margin out, is blocked now
  CHECK(g.blocked(g.ix(4 - kMargin / 2), g.iy(0.25), g.iz(5.25)));
  // the same hits again add nothing
  CHECK(!add_hits(g, grown, hits, boxes, s.p));

  // a hit 6 cm off a known wall (2x the lidar's 3 cm noise) seen from 0.5 m away still counts as the wall
  Box wall{{2, -1, 4}, {4, 1, 6}};
  Grid g2 = city_grid({wall});
  std::vector<Box> grown2{grow(wall, kMargin)};
  CHECK(!add_hits(g2, grown2, {{1.94, 0, 5}}, {wall}, {1.44, 0, 5}));
  CHECK(grown2.size() == 1);
}

TEST_CASE("replan: a dropped box the lidar sees cuts the path, the new path goes around it") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Vec3 start = g.center(g.ix(0.25), g.iy(0.25), g.iz(5.25));
  Vec3 goal = g.center(g.ix(18.25), g.iy(18.25), g.iz(5.25));
  auto path = smooth(astar(g, start, goal), grown);
  REQUIRE(path.size() >= 2);

  // a 2 m cube on the middle of the first leg, which the drone doesn't know about
  REQUIRE(norm(path[1] - path[0]) > 6);
  Vec3 mid = (path[0] + path[1]) * 0.5;
  Box dropped{mid - Vec3{1, 1, 1}, mid + Vec3{1, 1, 1}};
  auto world = boxes;
  world.push_back(dropped);

  // a scan from the start sees it, and the new cells cut the path
  Sensors sn = make_sensors(rtk(), 5);
  QuadState s = at(start);
  size_t known = grown.size();
  REQUIRE(add_hits(g, grown, scan(Lidar{}, sn, s, s, world), boxes, s.p));
  REQUIRE(path_blocked(path, {dropped}));

  // the replan goes from exactly where the drone thinks it is (off its cell center, so the setpoint
  // doesn't jump) to the goal and stays clear of the real box
  Vec3 from = start + Vec3{0.2, -0.15, 0.1};
  REQUIRE(g.ix(from.x) == g.ix(start.x));
  REQUIRE(g.iy(from.y) == g.iy(start.y));
  REQUIRE(g.iz(from.z) == g.iz(start.z));
  REQUIRE(replan(path, g, grown, known, from, goal));
  REQUIRE(path.size() >= 2);
  CHECK(norm(path.front() - from) < 1e-9);
  CHECK(norm(path.back() - goal) < 1e-9);
  CHECK(!path_blocked(path, {grow(dropped, kReach)}));
  // it comes back smoothed, so smoothing it again changes nothing
  CHECK(smooth(path, grown).size() == path.size());
}

TEST_CASE("replan: new boxes off the path leave it alone") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Vec3 start = g.center(g.ix(0.25), g.iy(0.25), g.iz(5.25));
  Vec3 goal = g.center(g.ix(18.25), g.iy(18.25), g.iz(5.25));
  auto path = smooth(astar(g, start, goal), grown);
  REQUIRE(path.size() >= 2);

  // an old hit cell the drone is already sitting in, like after a blocked start. it was planned around
  // once, so it mustn't set off a replan every scan
  grown.push_back({start - Vec3{0.5, 0.5, 0.5}, start + Vec3{0.5, 0.5, 0.5}});
  REQUIRE(path_blocked(path, {grown.back()}));

  // a new box high up in a far corner, nowhere near the path
  size_t known = grown.size();
  Box far{{-28, -28, 17}, {-27, -27, 18}};
  mark(g, far);
  grown.push_back(far);
  REQUIRE(!path_blocked(path, {far}));

  auto before = path;
  CHECK(!replan(path, g, grown, known, start, goal));
  REQUIRE(path.size() == before.size());
  for (size_t i = 0; i < path.size(); i++) CHECK(norm(path[i] - before[i]) == 0);
}

TEST_CASE("replan: a new box over the goal leaves no way through, the path comes back empty") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Vec3 start = g.center(g.ix(0.25), g.iy(0.25), g.iz(5.25));
  Vec3 goal = g.center(g.ix(18.25), g.iy(18.25), g.iz(5.25));
  auto path = smooth(astar(g, start, goal), grown);
  REQUIRE(path.size() >= 2);

  // something new sitting right on the goal
  size_t known = grown.size();
  Box on_goal{goal - Vec3{1, 1, 1}, goal + Vec3{1, 1, 1}};
  mark(g, on_goal);
  grown.push_back(on_goal);

  CHECK(replan(path, g, grown, known, start, goal));
  CHECK(path.empty());
}

// distance from a point to the outside of a box, 0 when inside
static double box_dist(Vec3 p, const Box& b) {
  double dx = std::max({b.lo.x - p.x, 0.0, p.x - b.hi.x});
  double dy = std::max({b.lo.y - p.y, 0.0, p.y - b.hi.y});
  double dz = std::max({b.lo.z - p.z, 0.0, p.z - b.hi.z});
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

TEST_CASE("add_hits: every cell close to the face it saw gets blocked, even where the hits crowd together") {
  Grid g = city_grid({});
  std::vector<Box> grown;
  Sensors sn = make_sensors(quiet(), 1);
  QuadState s = at({0.25, 0.25, 5.25});
  // a thin plate 5 m east, 4 m wide and 2 m tall, all inside the beams' 15 deg up and down
  Box plate{{5, -2, 4.25}, {5.1, 2, 6.25}};
  Box face{{5, -2, 4.25}, {5, 2, 6.25}};
  CHECK(add_hits(g, grown, scan(Lidar{}, sn, s, s, {plate}), {}, s.p));
  // every spot nearly the drone's margin from that face (less 0.15 m for the gaps between hits) has to be
  // blocked on the grid for a*, and inside one of the grown boxes for smoothing, checked on a 0.1 m lattice
  int near = 0, off_grid = 0, off_boxes = 0;
  for (double z = 3; z < 7.5; z += 0.1)
    for (double y = -3.5; y < 3.5; y += 0.1)
      for (double x = 3.5; x < 5; x += 0.1) {
        Vec3 p{x, y, z};
        if (box_dist(p, face) >= kMargin - 0.15) continue;
        near++;
        if (!g.blocked(g.ix(x), g.iy(y), g.iz(z))) off_grid++;
        bool inside = false;
        for (const Box& b : grown) inside = inside || box_dist(p, b) == 0;
        if (!inside) off_boxes++;
      }
  CHECK(near > 1000);
  CHECK(off_grid == 0);
  CHECK(off_boxes == 0);
}

TEST_CASE("add_hits: the side of a box seen after its front still gets its own boxes, so a path along it gets cut") {
  Grid g = city_grid({});
  std::vector<Box> grown;
  Sensors sn = make_sensors(quiet(), 1);
  Box cube{{4, -1, 4.25}, {6, 1, 6.25}};
  // first from straight in front, then from 1.5 m off its south side
  add_hits(g, grown, scan(Lidar{}, sn, at({0.25, 0.25, 5.25}), at({0.25, 0.25, 5.25}), {cube}), {}, Vec3{0.25, 0.25, 5.25});
  size_t before = grown.size();
  QuadState side = at({5, -2.5, 5.25});
  CHECK(add_hits(g, grown, scan(Lidar{}, sn, side, side, {cube}), {}, side.p));
  std::vector<Box> fresh(grown.begin() + long(before), grown.end());
  // a path 0.2 m off the south face only shows up as blocked against the new boxes
  CHECK(path_blocked({{3.5, -1.2, 5.25}, {6.5, -1.2, 5.25}}, fresh));

  // the strip of the south face the beams reach from there, 15 deg up and down over 1.5 m
  Box strip{{4, -1, 5.25 - 0.35}, {6, -1, 5.25 + 0.35}};
  int near = 0, off_boxes = 0;
  for (double z = 4; z < 6.5; z += 0.1)
    for (double y = -2; y < -1; y += 0.1)
      for (double x = 3; x < 7; x += 0.1) {
        Vec3 p{x, y, z};
        if (box_dist(p, strip) >= kMargin - 0.15) continue;
        near++;
        bool inside = false;
        for (const Box& b : grown) inside = inside || box_dist(p, b) == 0;
        if (!inside) off_boxes++;
      }
  CHECK(near > 500);
  CHECK(off_boxes == 0);
}

TEST_CASE("add_hits: a heading error smears far hits off known buildings, they still count as known") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Sensors sn = make_sensors(quiet(), 1);
  QuadState truth = at({0.25, 0.25, 5.25});
  // the estimate's heading is 0.025 rad off, about the worst the rtk flights had
  QuadState est = truth;
  est.q = axis_angle({0, 0, 1}, 0.025);
  auto hits = scan(Lidar{}, sn, truth, est, boxes);
  // some hits really are pushed well off their walls
  double off = 0;
  for (Vec3 h : hits) {
    double d = 1e9;
    for (const Box& b : boxes) d = std::min(d, box_dist(h, b));
    off = std::max(off, d);
  }
  CHECK(off > 0.3);
  auto before = g.occ;
  CHECK(!add_hits(g, grown, hits, boxes, est.p));
  CHECK(g.occ == before);
}

TEST_CASE("add_hits: a new box about a meter off a known building, seen from close, is not taken for the building") {
  Grid g = city_grid({});
  std::vector<Box> grown;
  Sensors sn = make_sensors(quiet(), 1);
  QuadState s = at({0.25, 0.25, 5.25});
  // a known building 5 m east, and a small new box in front of its corner, the face the drone sees
  // 1.1 to 1.4 m from the building. the tolerance at 4 m is 0.22 m, so all of it is new
  Box known{{5, 1, 0}, {7, 4, 10}}, fresh{{4, 0, 4.75}, {4.5, 0.5, 5.75}};
  CHECK(add_hits(g, grown, scan(Lidar{}, sn, s, s, {known, fresh}), {known}, s.p));
}

TEST_CASE("replan at speed: the new path starts where the drone stops braking, and following it starts at the drone") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Vec3 start = g.center(g.ix(0.25), g.iy(0.25), g.iz(5.25));
  Vec3 goal = g.center(g.ix(18.25), g.iy(18.25), g.iz(5.25));
  auto path = smooth(astar(g, start, goal), grown);
  REQUIRE(path.size() >= 2);
  REQUIRE(norm(path[1] - path[0]) > 8);

  // something new 6 m down the first leg, while the drone is flying it at 4 m/s
  Vec3 u = (path[1] - path[0]) * (1 / norm(path[1] - path[0]));
  Vec3 vel = u * 4;
  size_t known = grown.size();
  Box ahead = grow({start + u * 6 - Vec3{1, 1, 1}, start + u * 6 + Vec3{1, 1, 1}}, kMargin);
  mark(g, ahead);
  grown.push_back(ahead);

  REQUIRE(replan(path, g, grown, known, start, goal, &vel));
  // braking at kBrake from 4 m/s takes 1.6 m: the path's first leg is that braking, from the drone to where it
  // stops, and the velocity is kept for follow()
  Vec3 stop = start + u * (16 / (2 * kBrake));
  CHECK(norm(vel - u * 4) < 1e-12);
  REQUIRE(path.size() >= 3);
  CHECK(norm(path[0] - start) < 1e-9);
  CHECK(norm(path[1] - stop) < 1e-9);
  CHECK(norm(path.back() - goal) < 1e-9);
  CHECK(!path_blocked(path, {ahead}));
  // the setpoint picks up right where the drone is, at its speed
  Setpoint sp = follow(path, 0, 5, 3, 0, vel);
  CHECK(norm(sp.pos - start) < 1e-9);
  CHECK(norm(sp.vel - vel) < 1e-12);

  // the braking leg is part of the path, so something new on it sets off the next replan like any other leg
  Vec3 mid = (start + stop) * 0.5;
  size_t known2 = grown.size();
  Box on_brake = grow({mid - Vec3{0.1, 0.1, 0.1}, mid + Vec3{0.1, 0.1, 0.1}}, kMargin);
  mark(g, on_brake);
  grown.push_back(on_brake);
  Vec3 vel2 = vel * 0.8;
  CHECK(replan(path, g, grown, known2, start + u * 0.3, goal, &vel2));
}

TEST_CASE("replan at speed: when braking straight would come inside the margin of the new box, it plans from where it is like before") {
  auto boxes = city(3);
  Grid g = city_grid(boxes);
  std::vector<Box> grown;
  for (const Box& b : boxes) grown.push_back(grow(b, kMargin));
  Vec3 start = g.center(g.ix(0.25), g.iy(0.25), g.iz(5.25));
  Vec3 goal = g.center(g.ix(18.25), g.iy(18.25), g.iz(5.25));
  auto path = smooth(astar(g, start, goal), grown);
  REQUIRE(path.size() >= 2);

  // a small box 2.4 m ahead: past the 1.6 m it takes to stop from 4 m/s, and the drone's reach would clear it, but
  // the braking leg would come inside the planner's 0.79 m margin of it, closer than any planned leg is allowed
  Vec3 u = (path[1] - path[0]) * (1 / norm(path[1] - path[0]));
  Vec3 vel = u * 4;
  size_t known = grown.size();
  Box ahead = grow({start + u * 2.4 - Vec3{0.2, 0.2, 0.2}, start + u * 2.4 + Vec3{0.2, 0.2, 0.2}}, kMargin);
  mark(g, ahead);
  grown.push_back(ahead);

  REQUIRE(replan(path, g, grown, known, start, goal, &vel));
  // no braking leg: the velocity comes back zero and the path starts at the drone or the free cell next to it
  CHECK(norm(vel) == 0);
  REQUIRE(path.size() >= 2);
  CHECK(norm(path.front() - start) < 1.5);
  CHECK(norm(path.back() - goal) < 1e-9);
}

TEST_CASE("replan at speed: when there's no way on from where it would stop, it plans from where it is instead") {
  // open air, and a cage the drone is flying straight at, open towards it through a 1.2 m slot. the braking line
  // fits through the slot (it only needs the drone's 0.356 m reach each side) but a* keeps the 0.79 m margin and can't,
  // so from the stopping point inside the cage there's no way out
  Grid g = city_grid({});
  // 1.4 m out from the cage, far enough to be outside its margin, going fast enough to stop 2.7 m on, inside it
  Vec3 from{-1, 0, 5}, goal = g.center(g.ix(10), g.iy(0), g.iz(5)), vel{5.2, 0, 0};
  std::vector<Box> cage = {
      {{4.0, -2.2, 2.8}, {4.2, 2.2, 7.2}},   // back
      {{0.4, 2.0, 2.8}, {4.2, 2.2, 7.2}},    // left
      {{0.4, -2.2, 2.8}, {4.2, -2.0, 7.2}},  // right
      {{0.4, -2.2, 7.0}, {4.2, 2.2, 7.2}},   // top
      {{0.4, -2.2, 2.8}, {4.2, 2.2, 3.0}},   // bottom
      // the front, around a 1.2 m square slot
      {{0.4, 0.6, 2.8}, {0.6, 2.2, 7.2}},
      {{0.4, -2.2, 2.8}, {0.6, -0.6, 7.2}},
      {{0.4, -0.6, 5.6}, {0.6, 0.6, 7.2}},
      {{0.4, -0.6, 2.8}, {0.6, 0.6, 4.4}},
  };
  std::vector<Box> grown;
  for (const Box& b : cage) {
    grown.push_back(grow(b, kMargin));
    mark(g, grown.back());
  }
  Vec3 stop = from + vel * (norm(vel) / (2 * kBrake));
  REQUIRE(!g.blocked(g.ix(stop.x), g.iy(stop.y), g.iz(stop.z)));
  REQUIRE(astar(g, stop, goal).empty());

  std::vector<Vec3> path = {from, goal};
  REQUIRE(replan(path, g, grown, 0, from, goal, &vel));
  // it found the way round the outside, from the drone, flown from rest
  REQUIRE(path.size() >= 2);
  CHECK(norm(vel) == 0);
  CHECK(norm(path.front() - from) < 1e-9);
  CHECK(norm(path.back() - goal) < 1e-9);
}

TEST_CASE("react: no way through at speed brakes to a stop and holds, then goes on once there's a way again") {
  // open air, flying east at 4 m/s, and something new right on the goal
  Grid open = city_grid({}), g = open;
  Vec3 from = g.center(g.ix(-10), g.iy(0), g.iz(5)), goal = g.center(g.ix(10), g.iy(0), g.iz(5)), vel{4, 0, 0};
  std::vector<Box> grown = {grow({goal - Vec3{0.2, 0.2, 0.2}, goal + Vec3{0.2, 0.2, 0.2}}, kMargin)};
  mark(g, grown[0]);
  std::vector<Vec3> path = {from, goal};
  CHECK(!gave_up(path, g, goal));

  // it keeps its speed and gets a leg just long enough to brake it: 4^2 / (2 x 5) = 1.6 m
  Vec3 v = vel;
  REQUIRE(react(path, g, grown, 0, 0, from, goal, v, false));
  CHECK(gave_up(path, g, goal));
  REQUIRE(path.size() == 2);
  CHECK(norm(v - vel) < 1e-12);
  CHECK(norm(path[1] - (from + Vec3{1.6, 0, 0})) < 1e-9);

  // still blocked: trying again leaves the hold alone, and so does not trying
  std::vector<Vec3> hold = path;
  Vec3 still{};
  CHECK(!react(path, g, grown, 0, 0, hold[1], goal, still, true));
  CHECK(!react(path, g, grown, 0, 0, hold[1], goal, still, false));
  CHECK(path.size() == hold.size());
  CHECK(norm(path.back() - hold.back()) < 1e-12);

  // the way is clear again: the next try finds it, and only a try does
  CHECK(!react(path, open, {}, 0, 0, hold[1], goal, still, false));
  REQUIRE(react(path, open, {}, 0, 0, hold[1], goal, still, true));
  CHECK(!gave_up(path, open, goal));
  CHECK(norm(path.back() - goal) < 1e-9);
}

TEST_CASE("react: stopping inside the margin of a wall moves over to the closest spot that isn't") {
  // flying along a wall 0.5 m to the side, closer than any planned leg gets
  std::vector<Box> wall = {{{-20, 0.5, 0}, {20, 4, 20}}};
  Grid g = city_grid(wall);
  std::vector<Box> grown = {grow(wall[0], kMargin)};
  Vec3 goal = g.center(g.ix(10), g.iy(-5), g.iz(5)), from{0, 0, 5}, vel{3, 0, 0};
  std::vector<Vec3> path = {from, goal};
  Box on_goal = grow({goal - Vec3{0.2, 0.2, 0.2}, goal + Vec3{0.2, 0.2, 0.2}}, kMargin);
  mark(g, on_goal);
  grown.push_back(on_goal);
  REQUIRE(react(path, g, grown, 1, 1, from, goal, vel, false));
  // brakes along the wall first, then steps away from it
  REQUIRE(path.size() == 3);
  Vec3 end = path.back();
  CHECK(!g.blocked(g.ix(end.x), g.iy(end.y), g.iz(end.z)));
  CHECK(end.y < path[1].y);
  CHECK(norm(end - path[1]) < 1.5);
}

TEST_CASE("react: a new hit right by the goal doesn't push a drone that's already there away") {
  // hovering at its goal in open air when one new cell turns up 0.7 m to the side
  Grid g = city_grid({});
  Vec3 goal = g.center(g.ix(10), g.iy(0), g.iz(5));
  std::vector<Vec3> path = {{-10, 0, 5}, goal};
  std::vector<Box> grown = {grow({goal + Vec3{0, 0.6, -0.1}, goal + Vec3{0, 0.8, 0.1}}, kMargin)};
  mark(g, grown[0]);
  Vec3 still{};
  REQUIRE(react(path, g, grown, 0, 0, goal, goal, still, false));
  CHECK(path.size() == 1);
  CHECK(norm(path.back() - goal) < 1e-9);
}
