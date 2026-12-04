#pragma once

#include "lili2d/geometry/vec2.hpp"
#include "lili2d/physics/aabb_collider.hpp"
#include "physics/collision/types.hpp"

#include <cstdint>
#include <vector>

namespace lili::detail {

[[nodiscard]] OverlapHit
computeOverlap(const AABB2& box_a, const AABB2& box_b) noexcept;

[[nodiscard]] uint8_t
detectTouchingStaticSides(
    const AABB2& mover_box,
    const std::vector<AABB2>& static_rects
) noexcept;

[[nodiscard]] SweepHit
sweepAABB(
    const AABB2& moving_box,
    Vec2 movement_delta,
    const AABB2& target_box
) noexcept;

} // namespace lili::detail
