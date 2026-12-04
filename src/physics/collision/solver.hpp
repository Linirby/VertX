#pragma once

#include "physics/collision/types.hpp"

#include <vector>

namespace lili::detail {

void
resolveAgainstStatic(
    Mover& mover,
    const std::vector<ColliderShape>& static_shapes,
    float dt
) noexcept;

void
resolveDynamicPair(Mover& mover_a, Mover& mover_b, float dt) noexcept;

} // namespace lili::detail
