#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"
#include "lili2d/geometry/vec2.hpp"
#include "physics/collision/narrowphase.hpp"
#include "physics/collision/types.hpp"
#include <algorithm>
#include <cmath>

namespace lili::detail {

OverlapHit
computeOverlap(
    const CircleShape& circle_a,
    const CircleShape& circle_b
) noexcept
{
    OverlapHit res{};

    Vec2 diff = circle_a.center - circle_b.center;
    float r_sum = circle_a.radius + circle_b.radius;
    float dist_sq = diff.dot(diff);
    if (dist_sq >= r_sum * r_sum)
        return res;

    float dist = std::sqrt(dist_sq);
    if (dist_sq < 1e-8f)
        res.normal = { 0.0f, -1.0f };
    else
        res.normal = diff * (1.0f / dist);
    res.depth = r_sum - dist;

    res.hit = true;
    return res;
}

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

SweepHit
sweepCircle(
    const CircleShape& moving_circle,
    Vec2 delta,
    const CircleShape& target_circle
) noexcept
{
    SweepHit res{};

    float delta_len_sq = delta.dot(delta);
    if (delta_len_sq == 0.0f)
        return res;

    Vec2 diff = moving_circle.center - target_circle.center;
    float approach_proj = diff.dot(delta);
    if (approach_proj >= 0.0f)
        return res;

    float inflated_radius = moving_circle.radius + target_circle.radius;
    if (inflated_radius <= 0.0f)
        return res;

    float gap_sq = diff.dot(diff) - inflated_radius * inflated_radius;
    if (gap_sq < 0.0f)
        return res;

    float disc = approach_proj * approach_proj - delta_len_sq * gap_sq;
    if (disc <= 0.0f)
        return res;

    float entry_time = (-approach_proj - std::sqrt(disc)) / delta_len_sq;
    if (entry_time < 0.0f || entry_time >= 1.0f)
        return res;

    res.normal = (diff + delta * entry_time) * (1.0f / inflated_radius);
    res.hit_fraction = entry_time;
    res.hit = true;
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

} // namespace lili::detail
