#pragma once

#include "physics/collision/types.hpp"
#include <vector>

namespace lili::detail {

[[nodiscard]] OverlapHit
computeOverlap(
    const ColliderShape& shape_a,
    const ColliderShape& shape_b
) noexcept;

[[nodiscard]] SweepHit
sweepShape(
    const ColliderShape& moving_shape,
    Vec2 delta,
    const ColliderShape& target_shape
) noexcept;

[[nodiscard]] uint8_t
detectTouchingStaticSides(
    const ColliderShape& mover_shape,
    const std::vector<ColliderShape>& static_shapes
) noexcept;

} // namespace lili::detail
