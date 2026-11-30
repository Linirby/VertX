#pragma once

#include "lili2d/geometry/vec2.hpp"
#include <type_traits>
namespace lili {

/// @brief Physics component that reprensent a Dynamic Body
struct cDynamicBody
{
    /// @brief Tracks which sides of the body touched something on the last tick
    struct Contacts
    {
        bool top = false;    ///< Touching something above
        bool bottom = false; ///< Touching something below (e.g. grounded :3)
        bool left = false;   ///< Touching something on the left
        bool right = false;  ///< Touching something on the right
    };

    Vec2 force = {};               ///< Force accumulator
    Vec2 impulse = {};             ///< Impulse accumulator
    Vec2 damping = { 0.0f, 0.0f }; ///< Damping on both axes
    float bounciness = 0.0f;       ///< Restitution (0: no bounce, 1: elastic)
    float mass = 1.0f;             ///< Basically the mass :3
    Contacts contacts = {};        ///< Contact flags for collisions
};

static_assert(
    std::is_trivially_copyable_v<cDynamicBody>,
    "cDynamicBody component must be trivially copyable"
);

} // namespace lili
