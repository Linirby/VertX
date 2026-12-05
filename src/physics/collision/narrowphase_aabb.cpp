#include "physics/collision/narrowphase.hpp"

#include "lili2d/geometry/rect_shape.hpp"
#include "physics/collision/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace lili::detail {

namespace {

[[nodiscard]] bool
sweepAxis(
    float ray_origin,
    float ray_delta,
    float slab_min,
    float slab_max,
    float& entry_time,
    float& exit_time
) noexcept
{
    if (ray_delta == 0.0f)
        return ray_origin > slab_min && ray_origin < slab_max;

    entry_time = (slab_min - ray_origin) / ray_delta;
    exit_time = (slab_max - ray_origin) / ray_delta;
    if (entry_time > exit_time)
        std::swap(entry_time, exit_time);
    return true;
}

} // namespace

OverlapHit
computeOverlap(const RectShape& box_a, const RectShape& box_b) noexcept
{
    OverlapHit res{};
    if (!overlaps(box_a, box_b))
        return res;

    float overlap_x =
        std::min(box_a.max.x, box_b.max.x) - std::max(box_a.min.x, box_b.min.x);
    float overlap_y =
        std::min(box_a.max.y, box_b.max.y) - std::max(box_a.min.y, box_b.min.y);
    Vec2 center_diff = (box_a.min + box_a.max) - (box_b.min + box_b.max);

    if (overlap_x < overlap_y) {
        res.normal = { (center_diff.x < 0.0f) ? -1.0f : 1.0f, 0.0f };
        res.depth = overlap_x;
    } else {
        res.normal = { 0.0f, (center_diff.y < 0.0f) ? -1.0f : 1.0f };
        res.depth = overlap_y;
    }
    res.hit = true;
    return res;
}

uint8_t
detectTouchingSides(const RectShape& mover_box, const RectShape& wall) noexcept
{
    constexpr float touch_epsilon = 1e-3f;
    uint8_t blocked = BlockedSide::NONE;

    bool overlaps_y = mover_box.min.y < wall.max.y - touch_epsilon &&
                      mover_box.max.y > wall.min.y + touch_epsilon;
    if (overlaps_y) {
        if (std::abs(mover_box.max.x - wall.min.x) <= touch_epsilon)
            blocked |= BlockedSide::RIGHT;
        if (std::abs(mover_box.min.x - wall.max.x) <= touch_epsilon)
            blocked |= BlockedSide::LEFT;
    }

    bool overlaps_x = mover_box.min.x < wall.max.x - touch_epsilon &&
                      mover_box.max.x > wall.min.x + touch_epsilon;
    if (overlaps_x) {
        if (std::abs(mover_box.max.y - wall.min.y) <= touch_epsilon)
            blocked |= BlockedSide::BOTTOM;
        if (std::abs(mover_box.min.y - wall.max.y) <= touch_epsilon)
            blocked |= BlockedSide::TOP;
    }

    return blocked;
}

SweepHit
sweepRect(
    const RectShape& moving_box,
    Vec2 delta,
    const RectShape& target_box
) noexcept
{
    SweepHit res{};

    if (delta.dot(delta) == 0.0f)
        return res;

    Vec2 center = (moving_box.min + moving_box.max) * 0.5f;
    Vec2 half_size = (moving_box.max - moving_box.min) * 0.5f;
    Vec2 expanded_min = target_box.min - half_size;
    Vec2 expanded_max = target_box.max + half_size;

    constexpr float inf = std::numeric_limits<float>::infinity();
    float enter_x = -inf;
    float enter_y = -inf;
    float exit_x = inf;
    float exit_y = inf;

    bool sweep_x_res = sweepAxis(
        center.x, delta.x, expanded_min.x, expanded_max.x, enter_x, exit_x
    );
    bool sweep_y_res = sweepAxis(
        center.y, delta.y, expanded_min.y, expanded_max.y, enter_y, exit_y
    );
    if (!sweep_x_res || !sweep_y_res)
        return res;

    float entry_time = std::max(enter_x, enter_y);
    float exit_time = std::min(exit_x, exit_y);
    bool entry_time_is_oob = entry_time < 0.0f || entry_time >= 1.0f;
    if (entry_time >= exit_time || exit_time <= 0.0f || entry_time_is_oob)
        return res;

    res.normal = (enter_x > enter_y)
                     ? Vec2((delta.x > 0.0f) ? -1.0f : 1.0f, 0.0f)
                     : Vec2(0.0f, (delta.y > 0.0f) ? -1.0f : 1.0f);
    res.hit_fraction = entry_time;
    res.hit = true;
    return res;
}

} // namespace lili::detail
