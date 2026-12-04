#pragma once

#include "lili2d/geometry/vec2.hpp"
#include "lili2d/physics/aabb_collider.hpp"
#include "lili2d/physics/circle_collider.hpp"
#include "physics/collision/types.hpp"

#include <algorithm>
#include <cstdint>
#include <variant>
#include <vector>

namespace lili::detail {

// =============================================================================
// AABB

[[nodiscard]] OverlapHit
computeOverlap(const AABB2& box_a, const AABB2& box_b) noexcept;

[[nodiscard]] uint8_t
detectTouchingSides(const AABB2& mover_box, const AABB2& wall) noexcept;

[[nodiscard]] SweepHit
sweepAABB(
    const AABB2& moving_box,
    Vec2 delta,
    const AABB2& target_box
) noexcept;

// =============================================================================
// Circle & Mixed

[[nodiscard]] OverlapHit
computeOverlap(
    const CircleCollider& circle_a,
    const CircleCollider& circle_b
) noexcept;

[[nodiscard]] OverlapHit
computeOverlap(const CircleCollider& circle, const AABB2& box) noexcept;

[[nodiscard]] inline OverlapHit
computeOverlap(const AABB2& box, const CircleCollider& circle) noexcept
{
    OverlapHit res = computeOverlap(circle, box);
    res.normal = -res.normal;
    return res;
}

[[nodiscard]] SweepHit
sweepCircle(
    const CircleCollider& moving_circle,
    Vec2 delta,
    const CircleCollider& target_circle
) noexcept;

[[nodiscard]] SweepHit
sweepCircle(
    const CircleCollider& moving_circle,
    Vec2 delta,
    const AABB2& target_box
) noexcept;

[[nodiscard]] inline SweepHit
sweepAABB(
    const AABB2& moving_box,
    Vec2 delta,
    const CircleCollider& target_circle
) noexcept
{
    SweepHit res = sweepCircle(target_circle, -delta, moving_box);
    res.normal = -res.normal;
    return res;
}

[[nodiscard]] inline uint8_t
detectTouchingSides(
    const CircleCollider& mover_circle,
    const CircleCollider& static_circle
) noexcept
{
    constexpr float touch_epsilon = 1e-3f;
    Vec2 diff = mover_circle.center - static_circle.center;
    float dist_sq = diff.dot(diff);
    float max_dist = mover_circle.radius + static_circle.radius + touch_epsilon;
    if (dist_sq > 0.0f && dist_sq <= max_dist * max_dist)
        return sideInDirection(-diff);
    return BlockedSide::NONE;
}

[[nodiscard]] inline uint8_t
detectTouchingSides(
    const CircleCollider& mover_circle,
    const AABB2& wall
) noexcept
{
    constexpr float touch_epsilon = 1e-3f;
    Vec2 closest(
        std::clamp(mover_circle.center.x, wall.min.x, wall.max.x),
        std::clamp(mover_circle.center.y, wall.min.y, wall.max.y)
    );
    Vec2 diff = mover_circle.center - closest;
    float dist_sq = diff.dot(diff);
    float max_dist = mover_circle.radius + touch_epsilon;
    if (dist_sq > 0.0f && dist_sq <= max_dist * max_dist)
        return sideInDirection(-diff);
    return BlockedSide::NONE;
}

[[nodiscard]] inline uint8_t
detectTouchingSides(
    const AABB2& mover_box,
    const CircleCollider& static_circle
) noexcept
{
    constexpr float touch_epsilon = 1e-3f;
    Vec2 closest(
        std::clamp(static_circle.center.x, mover_box.min.x, mover_box.max.x),
        std::clamp(static_circle.center.y, mover_box.min.y, mover_box.max.y)
    );
    Vec2 diff = static_circle.center - closest;
    float dist_sq = diff.dot(diff);
    float max_dist = static_circle.radius + touch_epsilon;
    if (dist_sq > 0.0f && dist_sq <= max_dist * max_dist)
        return sideInDirection(diff);
    return BlockedSide::NONE;
}

// =============================================================================
// Shape Dispatch

[[nodiscard]] inline OverlapHit
computeOverlap(
    const ColliderShape& shape_a,
    const ColliderShape& shape_b
) noexcept
{
    return std::visit(
        [](const auto& a, const auto& b) -> OverlapHit {
            return computeOverlap(a, b);
        },
        shape_a,
        shape_b
    );
}

[[nodiscard]] inline SweepHit
sweepShape(
    const ColliderShape& moving_shape,
    Vec2 delta,
    const ColliderShape& target_shape
) noexcept
{
    return std::visit(
        [delta](const auto& moving, const auto& target) -> SweepHit {
            using MovingT = std::decay_t<decltype(moving)>;
            if constexpr (std::is_same_v<MovingT, AABB2>)
                return sweepAABB(moving, delta, target);
            else
                return sweepCircle(moving, delta, target);
        },
        moving_shape,
        target_shape
    );
}

[[nodiscard]] inline uint8_t
detectTouchingStaticSides(
    const ColliderShape& mover_shape,
    const std::vector<ColliderShape>& static_shapes
) noexcept
{
    uint8_t blocked = BlockedSide::NONE;
    for (const ColliderShape& wall : static_shapes) {
        blocked |= std::visit(
            [](const auto& mover, const auto& target) -> uint8_t {
                return detectTouchingSides(mover, target);
            },
            mover_shape,
            wall
        );
    }
    return blocked;
}

} // namespace lili::detail
