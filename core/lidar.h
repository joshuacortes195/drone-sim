#pragma once

#include "map.h"
#include "sensors.h"

#include <vector>

// velodyne vlp-16 (data sheet 63-9229 rev k): 16 beams from -15 to +15 deg, 2 deg apart, 360 deg around,
// 100 m, spun at 10 Hz. at 10 Hz the real one steps 0.2 deg around, this steps 2 deg to keep it cheap
struct Lidar {
  int beams = 16;
  double lowest = -15 * 3.14159265358979323846 / 180, spacing = 2 * 3.14159265358979323846 / 180;
  int steps = 180;
  double range = 100;
  double period = 0.1;
};

// one full turn of the lidar, taken all at once. distances come from where the drone really is (truth),
// the hits get placed in the world from where it thinks it is (est). only boxes reflect, the ground is known
std::vector<Vec3> scan(const Lidar& L, Sensors& sn, const QuadState& truth, const QuadState& est,
                       const std::vector<Box>& world);

// how close a hit has to be to a known building to count as that building: 0.1 m, over 3x the lidar's 3 cm
// noise, plus 0.03 m per meter away, since a heading error moves a hit sideways by range times the angle.
// 0.03 rad is just over the worst attitude error measured on the rtk flights (0.027 rad, results/lidar.md)
constexpr double kKnownTol = 0.1, kKnownAngle = 0.03;

// adds what the lidar saw to what the drone knows. hits on known buildings are skipped, and so are hits in a
// cell that already has one. every other hit's cell gets grown by the drone's margin, blocked on the grid and
// added to grown as a box for smoothing and replanning. from is where the drone thinks it is.
// true when anything new turned up
bool add_hits(Grid& g, std::vector<Box>& grown, const std::vector<Vec3>& hits, const std::vector<Box>& known,
              Vec3 from);

// the replan rule the page and lidar_report share. when the boxes add_hits just added (grown from new_from on)
// cut the path, plans a new one from where the drone thinks it is to the goal. true when it replanned.
// the new path is empty when there's no way through, the caller decides what to do then.
// vel, if given, is how fast the drone is going. it can't stop on the spot, so the new path's first leg is braking
// straight at kBrake from where it is to where it stops, the rest is planned from there, and vel stays for follow()
// to brake from. vel comes back zero when that braking leg would come closer to something than the planner's margin,
// end outside the flying area, or there's no way on from its end: then it plans from where it is, like a drone at rest
bool replan(std::vector<Vec3>& path, const Grid& g, const std::vector<Box>& grown, size_t new_from, Vec3 from,
            Vec3 goal, Vec3* vel = nullptr);

// true when the path stops short of the goal: the last replan found no way through and it's holding
bool gave_up(const std::vector<Vec3>& path, const Grid& g, Vec3 goal);

// one lidar turn's decision, the same for the page and the tools: replan() when the new boxes cut the path, and when there's
// no way through, brake straight ahead at kBrake and hold where that ends. it can't do better than that, whatever is ahead:
// told to stop on the spot it just slides further. if that leaves it inside the planner's margin of a building on its map
// (the first `buildings` boxes in grown) it moves over to the closest spot that isn't. only those: a new hit can be a wall it
// already knows misread, and one of those at the goal shouldn't push it away again (seed 432). from then on it plans again whenever retry is true, and keeps the hold
// it has until that finds something. true when the path changed
bool react(std::vector<Vec3>& path, const Grid& g, const std::vector<Box>& grown, size_t buildings, size_t new_from, Vec3 from,
           Vec3 goal, Vec3& vel, bool retry);
