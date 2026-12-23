#pragma once

namespace lili {

class ECSWorld;
class ThreadPool;

/// @brief Physics system that integrates velocity into entity positions.
class MovementSystem
{
public:
    /// @brief Saves each entity's previous position for interpolation and moves
    /// it forward by velocity * dt.
    /// @param registry The ECS registry containing movable entities.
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
