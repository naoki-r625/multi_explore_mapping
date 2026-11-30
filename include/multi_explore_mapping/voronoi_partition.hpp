#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <cstdint>
#include <string>
#include <vector>

/**
 * Multi-robot Voronoi territory partition over a shared occupancy grid.
 *
 * Given the merged map (published by icp_map_matching_node) and each active
 * robot's current world-frame position, computes for every free cell:
 *   - which robot "owns" it (nearest by geodesic distance through known
 *     free space — NOT straight-line distance, so walls correctly block
 *     ownership from leaking through them)
 *   - whether it falls inside a shared buffer band near a territory
 *     boundary, so that ICP map merging always has correspondence
 *     candidates near the seam between two robots' explored regions
 *
 * Distance is computed by one Dijkstra pass per robot over 8-connected free
 * cells (weight = resolution for orthogonal steps, resolution*sqrt(2) for
 * diagonal steps). Cells with value >= obstacle_threshold, or == -1
 * (unknown), are impassable.
 *
 * A cell that no robot can currently reach through known free space is left
 * unassigned (owner = -1). This is deliberate: a robot cannot meaningfully
 * "own" territory it has no known path to yet (this happens routinely early
 * in exploration, before two robots' separately-explored patches have been
 * connected in the merged map). Consumers must treat "my Voronoi cell has
 * no candidates" as a temporary condition, not a dead end — see
 * in_own_territory() below and the escape-hatch behaviour documented in
 * docs/voronoi_partition.md.
 */
namespace voronoi {

struct RobotPose {
    std::string name;   // e.g. "robot_1" (informational; index in the input
                        // vector is what actually identifies the robot)
    double x, y;         // world ("map") frame [m]
};

// Per-cell result of the multi-robot distance computation.
// All vectors are width*height long, row-major, matching the input
// OccupancyGrid's layout.
struct PartitionFields {
    int width = 0, height = 0;
    double resolution = 0.0;
    double origin_x = 0.0, origin_y = 0.0;

    std::vector<int8_t> owner;         // nearest robot index, or -1
    std::vector<int8_t> second_owner;  // second-nearest robot index, or -1
    std::vector<float>  dist_owner;    // [m] geodesic distance to owner
    std::vector<float>  dist_second;   // [m] geodesic distance to
                                       // second_owner (+inf if none reached)

    // Only meaningful where owner[i] < 0 (no robot's Dijkstra reached this
    // cell). Distinguishes two very different reasons for that:
    //   true  -> the input map itself is unknown (-1) here. The merged map
    //            just hasn't caught up with this robot's own live SLAM/scan
    //            yet (typical right at the current exploration frontier);
    //            this resolves itself within a recompute cycle or two.
    //   false -> the map already shows this cell as known free space, but
    //            Dijkstra still couldn't reach it from any robot's current
    //            position (a structurally disconnected pocket -- e.g. on
    //            the far side of a wall/obstacle that blocks the only known
    //            path there). This is not a timing artifact and should be
    //            treated like it belongs to nobody, the same as another
    //            robot's confirmed territory.
    std::vector<uint8_t> unreached_is_unknown;
};

// Runs one Dijkstra per robot and combines the resulting distance fields.
// obstacle_threshold matches the convention used elsewhere in this package
// (icp_map_matching_node, frontier detection): cell values >= this are
// treated as obstacle/inflated and block propagation.
//
// `previous` + `hysteresis_margin_m` add optional stability across calls:
// since ownership is otherwise recomputed from scratch every cycle from
// live robot positions, two robots that happen to be roughly equidistant
// from a region can flip which one owns it cycle to cycle (e.g. as they
// move, or as a newly-discovered corridor changes the geodesic distance),
// which sends whichever robot just lost that region backtracking toward
// territory it had already covered. When `previous` is non-null and
// `hysteresis_margin_m > 0`, a cell's previous owner (looked up in
// `previous` by world coordinates, so this still works across recomputes
// where the map's bounding box has grown/shifted) retains ownership unless a
// challenger is closer by more than the margin. The published distance fields
// remain raw geodesic distances; only ownership uses the deadband. Pass
// previous=nullptr (the default) to get the original stateless behaviour.
PartitionFields compute_partition(
    const nav_msgs::msg::OccupancyGrid& map,
    const std::vector<RobotPose>& robots,
    int8_t obstacle_threshold = 50,
    const PartitionFields* previous = nullptr,
    double hysteresis_margin_m = 0.0);

// Looks up the owning robot index recorded in `fields` at world position
// (wx, wy). Returns -1 if that position falls outside fields' spatial
// coverage or has no recorded owner there. Used to implement the
// hysteresis ownership decision in compute_partition() above.
int8_t owner_at(const PartitionFields& fields, double wx, double wy);

// Builds robot `robot_index`'s publishable territory mask from `fields`.
// Cell values:
//   100 -> exclusively this robot's territory
//    50 -> shared buffer band (this robot + a neighbour are both within
//          buffer_width_m of each other's distance at this cell)
//     0 -> another robot's exclusive territory
//    -1 -> unassigned (unreached by any robot yet)
nav_msgs::msg::OccupancyGrid build_mask(
    const PartitionFields& fields,
    int robot_index,
    double buffer_width_m);

// Consumer-side helper: true if (wx, wy) falls inside this robot's own
// territory according to `mask` (cell value 50 or 100). Only an explicit
// value of 0 (confirmed another robot's exclusive territory) rejects it;
// out-of-coverage and unassigned (-1) cells are treated as unconstrained
// (true), since the mask only ever covers currently-known map area and a
// candidate just beyond its edge should not be blocked purely because the
// mask hasn't caught up (see voronoi_partition.md's distinction between
// "known unreached" (-1) and "structurally disconnected" (0) in build_mask()).
//
// `search_radius_m` (default 0.0 = off) handles a related but different
// case: sensor-based exploration (sensor_explore_node / sensor_mb_explore_node)
// computes candidate targets directly from the live raw scan, so they are
// routinely well beyond the merged map's current extent — i.e. truly outside
// `mask`'s coverage, not just in a cell the mask hasn't resolved yet within
// otherwise-known area. For those, "unconstrained" defeats the purpose of
// partitioning at all (practically every candidate passes). When
// search_radius_m > 0 and the exact cell has no information (out of bounds
// or -1), this searches outward in the grid (ring by ring, up to that radius
// in metres) for the nearest cell that IS assigned (0 or 50/100), and
// answers using that cell's ownership instead — i.e. "assign the point to
// whichever robot's territory is nearest". The ring scan order is not
// strictly Euclidean-distance-sorted, so the result can be off by about one
// cell's width within the ring it stops at; this is acceptable for scoring
// a frontier candidate. Falls back to unconstrained (true) if nothing is
// found within the radius.
bool in_own_territory(const nav_msgs::msg::OccupancyGrid& mask,
                      double wx, double wy,
                      double search_radius_m = 0.0);

}  // namespace voronoi
