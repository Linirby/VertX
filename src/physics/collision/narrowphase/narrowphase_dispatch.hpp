#pragma once

#include "lili2d/physics/collision_rules.hpp"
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
    const MovingCollider& mover_shape,
    const std::vector<StaticCollider>& static_shapes,
    const CollisionRules* rules
) noexcept;

} // namespace lili::detail
