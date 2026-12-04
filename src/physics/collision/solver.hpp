#pragma once

#include "lili2d/physics/aabb_collider.hpp"
#include "physics/collision/types.hpp"

#include <vector>

namespace lili::detail {

void
resolveAgainstStatic(
    Mover& mover,
    const std::vector<AABB2>& static_rects,
    float dt
) noexcept;

void
resolveDynamicPair(Mover& mover_a, Mover& mover_b, float dt) noexcept;

} // namespace lili::detail
