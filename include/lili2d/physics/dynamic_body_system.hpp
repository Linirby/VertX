#pragma once

namespace lili {

class ECSWorld;
class ThreadPool;

/// @brief Physics system that turns forces, impulses, and damping into
/// velocity.
class DynamicBodySystem
{
public:
    /// @brief Applies accumulated forces, one-shot impulses, and damping to
    /// every entity with cDynamicBody and cVelocity.
    /// @param registry The ECS registry containing the physics entities.
    /// @param dt Fixed timestep delta time in seconds.
    /// @param thread_pool Optional thread pool to run updates in parallel.
    static void
    fixedUpdate(
        ECSWorld& registry,
        float dt,
        ThreadPool* thread_pool = nullptr
    );
};

} // namespace lili
