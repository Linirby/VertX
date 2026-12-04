#include "physics/collision/types.hpp"

#include <cmath>

namespace lili::detail {

uint8_t
sideInDirection(Vec2 direction) noexcept
{
    if (direction.x > 0.0f)
        return BlockedSide::RIGHT;
    if (direction.x < 0.0f)
        return BlockedSide::LEFT;
    if (direction.y > 0.0f)
        return BlockedSide::BOTTOM;
    if (direction.y < 0.0f)
        return BlockedSide::TOP;
    return BlockedSide::NONE;
}

bool
isBlockedInDirection(uint8_t blocked_sides, Vec2 direction) noexcept
{
    return (blocked_sides & sideInDirection(direction)) != 0;
}

AABB2
makeWorldAABB(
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
    return AABB2(top_left, world_size);
}

} // namespace lili::detail
