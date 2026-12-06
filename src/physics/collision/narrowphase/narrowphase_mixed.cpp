#include "physics/collision/narrowphase/narrowphase_mixed.hpp"
#include "physics/collision/narrowphase/narrowphase_aabb.hpp"
#include "physics/collision/narrowphase/narrowphase_circle.hpp"
#include <algorithm>

namespace lili::detail {

OverlapHit
computeOverlap(const CircleShape& circle, const RectShape& box) noexcept
{
    OverlapHit res{};

    Vec2 closest = {
        std::clamp(circle.center.x, box.min.x, box.max.x),
        std::clamp(circle.center.y, box.min.y, box.max.y),
    };
    Vec2 diff = circle.center - closest;
    float dist_sq = diff.dot(diff);

    if (dist_sq > 0) {
        if (dist_sq >= circle.radius * circle.radius)
            return res;
        float dist = std::sqrt(dist_sq);
        res.normal = diff * (1.0f / dist);
        res.depth = circle.radius - dist;
        res.hit = true;
        return res;
    }

    float left_dist = circle.center.x - box.min.x;
    float right_dist = box.max.x - circle.center.x;
    float top_dist = circle.center.y - box.min.y;
    float bottom_dist = box.max.y - circle.center.y;

    float min_dist = left_dist;
    Vec2 min_normal = Vec2(-1.0f, 0.0f);
    if (right_dist < min_dist) {
        min_dist = right_dist;
        min_normal = Vec2(1.0f, 0.0f);
    }
    if (top_dist < min_dist) {
        min_dist = top_dist;
        min_normal = Vec2(0.0f, -1.0f);
    }
    if (bottom_dist < min_dist) {
        min_dist = bottom_dist;
        min_normal = Vec2(0.0f, 1.0f);
    }
    res.normal = min_normal;
    res.depth = circle.radius + min_dist;
    res.hit = true;
    return res;
}

OverlapHit
computeOverlap(const RectShape& box, const CircleShape& circle) noexcept
{
    OverlapHit res = computeOverlap(circle, box);
    res.normal = -res.normal;
    return res;
}

SweepHit
sweepCircle(
    const CircleShape& moving_circle,
    Vec2 delta,
    const RectShape& target_box
) noexcept
{
    if (delta.dot(delta) == 0.0f)
        return {};

    float r = moving_circle.radius;
    RectShape point_box = getRectShape(moving_circle.center, Vec2(0.0f, 0.0f));

    RectShape outer_box{
        target_box.min - Vec2(r, r),
        target_box.max + Vec2(r, r),
    };
    if (!contains(outer_box, moving_circle.center) &&
        !sweepRect(point_box, delta, outer_box).hit)
        return {};

    if (overlaps(moving_circle, target_box))
        return {};

    SweepHit earliest{};
    auto consider = [&](const SweepHit& candidate) {
        if (candidate.hit && candidate.hit_fraction < earliest.hit_fraction)
            earliest = candidate;
    };

    RectShape horiz_box{
        { target_box.min.x - r, target_box.min.y },
        { target_box.max.x + r, target_box.max.y },
    };
    consider(sweepRect(point_box, delta, horiz_box));

    RectShape vert_box{
        { target_box.min.x, target_box.min.y - r },
        { target_box.max.x, target_box.max.y + r },
    };
    consider(sweepRect(point_box, delta, vert_box));

    CircleShape moving_point{ moving_circle.center, 0.0f };
    const Vec2 corners[4] = {
        { target_box.min.x, target_box.min.y },
        { target_box.max.x, target_box.min.y },
        { target_box.min.x, target_box.max.y },
        { target_box.max.x, target_box.max.y },
    };
    for (Vec2 corner : corners)
        consider(sweepCircle(moving_point, delta, CircleShape{ corner, r }));

    return earliest;
}

[[nodiscard]] SweepHit
sweepRect(
    const RectShape& moving_box,
    Vec2 delta,
    const CircleShape& target_circle
) noexcept
{
    SweepHit res = sweepCircle(target_circle, -delta, moving_box);
    res.normal = -res.normal;
    return res;
}

[[nodiscard]] uint8_t
detectTouchingSides(
    const CircleShape& mover_circle,
    const RectShape& wall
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

[[nodiscard]] uint8_t
detectTouchingSides(
    const RectShape& mover_box,
    const CircleShape& static_circle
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

} // namespace lili::detail
