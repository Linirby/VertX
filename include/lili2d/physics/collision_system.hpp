#pragma once

namespace lili {

class ECSRegistry;

/// @brief Physics system that resolves 2D box collisions each fixed tick.
class CollisionSystem
{
public:
    /// @brief Resolves static and dynamic AABB collisions and refreshes contact
    /// flags on dynamic bodies.
    /// @param registry The ECS registry to run collision checks on.
    /// @param dt Fixed timestep delta time in seconds.
    static void
    fixedUpdate(ECSRegistry& registry, float dt);
};

} // namespace lili
