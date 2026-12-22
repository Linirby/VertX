#pragma once

#include "lili2d/components/circle_collider.hpp"
#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"
#include "lili2d/geometry/vec2.hpp"
#include "lili2d/physics/collision_rules.hpp"

#include <cstdint>
#include <variant>

namespace lili::detail {

constexpr float TOUCH_EPSILON = 1e-3f;

using ColliderShape = std::variant<RectShape, CircleShape>;
using ColliderRef = std::variant<const cRectCollider*, const cCircleCollider*>;

enum BlockedSide : uint8_t
{
    NONE = 0,
    TOP = 1 << 0,    // blocked from moving up (-Y)
    BOTTOM = 1 << 1, // blocked from moving down (+Y)
    LEFT = 1 << 2,   // blocked from moving left (-X)
    RIGHT = 1 << 3,  // blocked from moving right (+X)
};

struct SweepHit
{
    bool hit = false;
    float hit_fraction = 1.0f;
    Vec2 normal{};
};

struct OverlapHit
{
    bool hit = false;
    float depth = 0.0f;
    Vec2 normal{};
};

struct StaticCollider
{
    uint8_t group = 0;
    uint32_t entity = 0;
    ColliderShape shape;
};

struct MovingCollider
{
    cTransform* transform;
    cVelocity* velocity;
    ColliderRef collider;
    cDynamicBody* body;
    uint32_t entity = 0;
    CollisionGroup group = 0;
    uint8_t blocked_sides = BlockedSide::NONE;
};

[[nodiscard]] uint8_t
sideInDirection(Vec2 direction) noexcept;

[[nodiscard]] bool
isBlockedInDirection(uint8_t blocked_sides, Vec2 direction) noexcept;

[[nodiscard]] RectShape
makeWorldRect(
    const cTransform& transform,
    const cRectCollider& collider
) noexcept;

[[nodiscard]] CircleShape
makeWorldCircle(
    const cTransform& transform,
    const cCircleCollider& collider
) noexcept;

[[nodiscard]] ColliderShape
makeWorldShape(
    const cTransform& transform,
    const ColliderRef& collider
) noexcept;

} // namespace lili::detail
