#include "../src/checked_lateral_turn.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>

int main() {
  using sim_collab::checkedLateralTurn;
  const auto clear = [](double) { return true; };
  const auto goal = [](double angle) { return angle <= -2.68 + 1e-10; };
  const auto near = [](double x, double y) { return std::abs(x-y) < 1e-9; };
  assert(near(checkedLateralTurn(clear, goal), -2.68));
  assert(checkedLateralTurn([](double a) { return std::abs(a + 0.10) > .001; }, goal) == 0.0);
  assert(checkedLateralTurn([](double a) { return a != 0.0; }, goal) == 0.0);
  assert(checkedLateralTurn(clear, [](double) { return false; }) == 0.0);
  assert(near(checkedLateralTurn(clear, [](double a) { return a > .35 || a < -.06; }), -.08));
  assert(near(checkedLateralTurn([](double a) { return a >= 0.; },
                                 [](double a) { return std::abs(a) > .09; }), .12));
}
