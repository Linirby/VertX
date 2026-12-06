#include "physics/collision/narrowphase/narrowphase_circle.hpp"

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

uint8_t
detectTouchingSides(
    const CircleShape& mover_circle,
    const CircleShape& static_circle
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

} // namespace lili::detail
