#pragma once

#include "physics/collision/types.hpp"

namespace lili::detail {

[[nodiscard]] OverlapHit
computeOverlap(
    const CircleShape& circle_a,
    const CircleShape& circle_b
) noexcept;

[[nodiscard]] SweepHit
sweepCircle(
    const CircleShape& moving_circle,
    Vec2 delta,
    const CircleShape& target_circle
) noexcept;

[[nodiscard]] uint8_t
detectTouchingSides(
    const CircleShape& mover_circle,
    const CircleShape& static_circle
) noexcept;

} // namespace lili::detail
