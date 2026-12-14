#pragma once

#include "physics/collision/types.hpp"

namespace lili::detail {

[[nodiscard]] OverlapHit
computeOverlap(const RectShape& box_a, const RectShape& box_b) noexcept;

[[nodiscard]] uint8_t
detectTouchingSides(const RectShape& mover_box, const RectShape& wall) noexcept;

[[nodiscard]] SweepHit
sweepRect(
    const RectShape& moving_box,
    Vec2 delta,
    const RectShape& target_box
) noexcept;

} // namespace lili::detail
