#include "../src/parking_turn_clearance.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

using sim_collab::TurnClearanceObstacle;
using sim_collab::checkedFullTurn;

int main() {
  // nav_scene configures x=[-0.165,0.190], y=+/-0.133; costmap_2d
  // applies its default 0.01 m padding, yielding the conservative box below.
  const double unpadded_front = 0.190, unpadded_rear = -0.165, unpadded_half_width = 0.133;
  const double front = 0.200, rear = -0.175, half_width = 0.143;
  const double cell = 0.0125, raster = 0.015 + 0.025 / std::sqrt(2.0) + 0.045;
  double margin = 0;

  assert(checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, {}, &margin));
  assert(std::abs(margin - 0.15) < 1e-12);
  assert(checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, {}, &margin, 0.15));
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, {}, &margin, 0.151));
  assert(std::abs(margin - 0.15) < 1e-12);

  // Regression: an obstacle 0.25 m from the base lies outside the raw
  // footprint sweep but inside the 1 cm padded sweep; never approve it.
  std::vector<TurnClearanceObstacle> padding_regression{{0.25, 0.0, 0.0, 0.0}};
  assert(checkedFullTurn(0, 0, 0, 0.025, unpadded_front, unpadded_rear,
                         unpadded_half_width, padding_regression, &margin));
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width,
                          padding_regression, &margin));

  // A wall uses the planner's half-cell pad and is safe throughout the turn.
  std::vector<TurnClearanceObstacle> wall{{0.34, 0.0, cell, 0.0}};
  assert(checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, wall, &margin));
  assert(margin > 0.02);

  // The same return as a cone carries both planner laser reserves and blocks
  // at an intermediate corner angle even though the initial angle is clear.
  std::vector<TurnClearanceObstacle> cone{{0.34, 0.0, raster, 0.045}};
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, cone, &margin, 0.0));
  assert(margin < 0);

  // The planner's 8 mm stop margin rejects a geometrically non-overlapping
  // turn that its local planner would still refuse to execute.
  std::vector<TurnClearanceObstacle> too_tight{{0.425, 0.0, raster, 0.045}};
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, too_tight, &margin));
  assert(margin >= 0 && margin < 0.008);
  std::vector<TurnClearanceObstacle> enough_margin{{0.430, 0.0, raster, 0.045}};
  assert(checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, enough_margin, &margin));
  assert(margin >= 0.008);

  // A front boundary at the initial orientation can still intersect during a turn.
  std::vector<TurnClearanceObstacle> boundary{{front + raster + 0.045, 0.0, raster, 0.045}};
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, boundary));

  assert(!checkedFullTurn(0, 0, 0, 0, front, rear, half_width, {}, &margin));
  assert(!checkedFullTurn(std::numeric_limits<double>::quiet_NaN(), 0, 0, 0.025,
                          front, rear, half_width, {}, &margin));
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, {}, &margin, -0.001));
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width, {}, &margin,
                          std::numeric_limits<double>::quiet_NaN()));
  assert(!checkedFullTurn(0, 0, 0, std::numeric_limits<double>::denorm_min(),
                          front, rear, half_width, {}, &margin));
  assert(!checkedFullTurn(0, 0, 0, 0.025, front, rear, half_width,
                          {{0, 0, -0.1, 0}}, &margin));
  return 0;
}
