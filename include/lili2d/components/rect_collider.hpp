#pragma once

#include "lili2d/geometry/vec2.hpp"
#include <cstdint>
#include <type_traits>
namespace lili {

/// @brief Physics component that represents a Box collider
struct cRectCollider
{
    Vec2 offset{};        ///< Offset from the entity position (cTransform::pos)
    Vec2 size{};          ///< Size of the box
    uint8_t group = 0;    ///< Group of the collider
    bool physical = true; ///< True stops entities, False acts as a trigger zone
};

static_assert(
    std::is_trivially_copyable_v<cRectCollider>,
    "cRectCollider component must be trivially copyable"
);

} // namespace lili
