#pragma once

#include "physics/collision/types.hpp"

namespace lili::detail {

[[nodiscard]] OverlapHit
computeOverlap(const CircleShape& circle, const RectShape& box) noexcept;

[[nodiscard]] OverlapHit
computeOverlap(const RectShape& box, const CircleShape& circle) noexcept;

[[nodiscard]] SweepHit
sweepCircle(
    const CircleShape& moving_circle,
    Vec2 delta,
    const RectShape& target_box
) noexcept;

[[nodiscard]] SweepHit
sweepRect(
    const RectShape& moving_box,
    Vec2 delta,
    const CircleShape& target_circle
) noexcept;

[[nodiscard]] uint8_t
detectTouchingSides(
    const CircleShape& mover_circle,
    const RectShape& wall
) noexcept;

[[nodiscard]] uint8_t
detectTouchingSides(
    const RectShape& mover_box,
    const CircleShape& static_circle
) noexcept;

} // namespace lili::detail
