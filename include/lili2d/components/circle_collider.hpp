#pragma once

#include "lili2d/geometry/vec2.hpp"
#include <cstdint>
#include <type_traits>

namespace lili {

struct cCircleCollider
{
    Vec2 offset{};        ///< Offset from the entity position (cTransform::pos)
    float radius = 1.0f;  ///< Radius of the circle
    uint8_t group = 0;    ///< Group of the collider
    bool physical = true; ///< True stops entities, False acts as a trigger zone
};

static_assert(
    std::is_trivially_copyable_v<cCircleCollider>,
    "cCircleCollider component must be trivially copyable"
);

} // namespace lili
