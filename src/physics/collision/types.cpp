#include "physics/collision/types.hpp"

#include <algorithm>
#include <cmath>
#include <variant>

namespace lili::detail {

uint8_t
sideInDirection(Vec2 direction) noexcept
{
    float abs_x = std::abs(direction.x);
    float abs_y = std::abs(direction.y);
    float max_abs = std::max(abs_x, abs_y);
    if (max_abs == 0.0f)
        return BlockedSide::NONE;

    float threshold = max_abs * 0.25f;
    uint8_t sides = BlockedSide::NONE;
    if (abs_x > threshold)
        sides |= (direction.x > 0.0f) ? BlockedSide::RIGHT : BlockedSide::LEFT;
    if (abs_y > threshold)
        sides |= (direction.y > 0.0f) ? BlockedSide::BOTTOM : BlockedSide::TOP;
    return sides;
}

bool
isBlockedInDirection(uint8_t blocked_sides, Vec2 direction) noexcept
{
    uint8_t required = sideInDirection(direction);
    return required != BlockedSide::NONE &&
           (blocked_sides & required) == required;
}

RectShape
makeWorldRect(
    const cTransform& transform,
    const cRectCollider& collider
) noexcept
{
    auto apply_scale = [](Vec2 value, Vec2 scale) -> Vec2 {
        return { value.x * std::abs(scale.x), value.y * std::abs(scale.y) };
    };
    Vec2 world_size = apply_scale(collider.size, transform.scale);
    Vec2 world_offset = apply_scale(collider.offset, transform.scale);
    Vec2 top_left = (transform.pos + world_offset) - world_size * 0.5f;
    return getRectShape(top_left, world_size);
}

CircleShape
makeWorldCircle(
    const cTransform& transform,
    const cCircleCollider& collider
) noexcept
{
    float scale_x = std::abs(transform.scale.x);
    float scale_y = std::abs(transform.scale.y);
    Vec2 world_offset(collider.offset.x * scale_x, collider.offset.y * scale_y);
    float world_radius = collider.radius * std::max(scale_x, scale_y);
    return CircleShape{ transform.pos + world_offset, world_radius };
}

ColliderShape
makeWorldShape(
    const cTransform& transform,
    const ColliderRef& collider
) noexcept
{
    return std::visit(
        [&](const auto* col) -> ColliderShape {
            using T = std::decay_t<decltype(*col)>;
            if constexpr (std::is_same_v<T, cRectCollider>)
                return makeWorldRect(transform, *col);
            else
                return makeWorldCircle(transform, *col);
        },
        collider
    );
}

} // namespace lili::detail
