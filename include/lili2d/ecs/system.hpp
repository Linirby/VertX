#pragma once

#include <cstdint>

#include "lili2d/core/thread_pool.hpp"
#include "lili2d/ecs/ecs_registry.hpp"
#include "lili2d/ecs/ecs_view.hpp"
#include "lili2d/ecs/entity.hpp"

namespace lili {

/// @brief Non-templated base class for all ECS systems, enabling polymorphic
/// storage.
class SystemBase
{
public:
    /// @brief Default virtual destructor.
    virtual ~SystemBase() = default;

    /// @brief Runs the system update loop. Decides dynamically between
    /// single-threaded and parallel execution.
    /// @param registry The ECSRegistry.
    /// @param dt Delta time.
    /// @param thread_pool Pointer to the ThreadPool. If nullptr, runs
    /// single-threaded.
    virtual void
    run(ECSRegistry& registry, float dt, ThreadPool* thread_pool) = 0;
};

/// @brief Templated base class for all ECS systems operating on a specific
/// set of component types.
/// @tparam Components The component types this system iterates over.
template<typename... Components>
class System : public SystemBase
{
public:
    /// @brief Virtual destructor.
    virtual ~System() = default;

    /// @brief Set the entity count threshold at which multithreading is
    /// enabled.
    /// @param threshold The threshold you want to use.
    void
    setParallelThreshold(uint32_t threshold) noexcept
    {
        if (threshold < 2)
            threshold = 2;
        parallel_threshold = threshold;
    }

    /// @brief Get the entity count threshold at which multithreading is
    /// enabled.
    /// @return The entity count threshold.
    [[nodiscard]] uint32_t
    getParallelThreshold() const noexcept
    {
        return parallel_threshold;
    }

    /// @brief Virtual method that the user overrides to define logic for a
    /// single entity.
    /// @param registry Reference to the ECSRegistry.
    /// @param entity The current entity.
    /// @param component References to the target components.
    /// @param dt Delta time.
    virtual void
    updateEntity(
        ECSRegistry& registry,
        Entity entity,
        Components&... component,
        float dt
    ) = 0;

    /// @brief Overridden runner that manages execution strategies via ECSView.
    void
    run(ECSRegistry& registry, float dt, ThreadPool* thread_pool) override
    {
        ECSView<Components...>(registry).parallelEach(
            thread_pool,
            [this, &registry, dt](Entity entity, Components&... comps) {
                updateEntity(registry, entity, comps..., dt);
            },
            parallel_threshold
        );
    }

private:
    uint32_t parallel_threshold = 2;
};

} // namespace lili
