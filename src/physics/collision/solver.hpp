#pragma once

#include "lili2d/physics/collision_rules.hpp"
#include "physics/collision/types.hpp"

#include <vector>

namespace lili::detail {

void
resolveAgainstStatic(
    MovingCollider& mover,
    const std::vector<StaticCollider>& static_colliders,
    float dt,
    const CollisionRules* rules
) noexcept;

void
resolveDynamicPair(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    float dt,
    const CollisionRules* rules
) noexcept;

} // namespace lili::detail
