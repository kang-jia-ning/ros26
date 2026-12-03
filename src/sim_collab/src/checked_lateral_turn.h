#pragma once

namespace sim_collab {

// Used only when all normal translations, turns and escape steps failed.
// Stop searching a direction at its first blocked angle, not just at a blocked endpoint.
template <class ClearAngle, class HasChord>
double checkedLateralTurn(ClearAngle clear, HasChord has_chord) {
  if (!clear(0.0)) return 0.0;
  bool left = true, right = true;
  for (int step = 1; step <= 78 && (left || right); ++step) {
    for (int side = 0; side < 2; ++side) {
      bool& open = side == 0 ? left : right;
      if (!open) continue;
      const double increment = side == 0 ? 0.04 : -0.04;
      const double turn = step * increment;
      open = clear(turn - 0.5 * increment) && clear(turn);
      if (open && has_chord(turn)) return turn;
    }
  }
  return 0.0;
}

}  // namespace sim_collab
