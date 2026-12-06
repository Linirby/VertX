#include "lili2d/physics/collision_system.hpp"

#include "lili2d/components/circle_collider.hpp"
#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/ecs/ecs_view.hpp"
#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/solver.hpp"
#include "physics/collision/types.hpp"

#include <cstddef>
#include <vector>

namespace lili {

namespace {

void
resetContacts(ECSRegistry& registry)
{
    ECSView<cDynamicBody>(registry).each([](Entity, cDynamicBody& body) {
        body.contacts = {};
    });
}

[[nodiscard]] std::vector<detail::ColliderShape>
collectStaticShapes(ECSRegistry& registry)
{
    std::vector<detail::ColliderShape> static_shapes;
    ECSView<cTransform, cRectCollider>(registry).each(
        [&](Entity entity,
            const cTransform& transform,
            const cRectCollider& collider) {
            if (collider.physical && !registry.hasComponent<cVelocity>(entity))
                static_shapes.emplace_back(
                    detail::makeWorldRect(transform, collider)
                );
        }
    );
    ECSView<cTransform, cCircleCollider>(registry).each(
        [&](Entity entity,
            const cTransform& transform,
            const cCircleCollider& collider) {
            if (collider.physical && !registry.hasComponent<cVelocity>(entity))
                static_shapes.emplace_back(
                    detail::makeWorldCircle(transform, collider)
                );
        }
    );
    return static_shapes;
}

[[nodiscard]] std::vector<detail::Mover>
collectMovers(ECSRegistry& registry)
{
    std::vector<detail::Mover> movers;
    auto push_mover = [&](Entity entity,
                          cTransform& transform,
                          cVelocity& velocity,
                          detail::ColliderRef collider) {
        auto* body = registry.hasComponent<cDynamicBody>(entity)
                         ? &registry.getComponent<cDynamicBody>(entity)
                         : nullptr;
        movers.push_back(
            { &transform, &velocity, collider, body, detail::BlockedSide::NONE }
        );
    };

    ECSView<cTransform, cVelocity, cRectCollider>(registry).each(
        [&](Entity entity,
            cTransform& transform,
            cVelocity& velocity,
            const cRectCollider& collider) {
            if (collider.physical)
                push_mover(entity, transform, velocity, &collider);
        }
    );
    ECSView<cTransform, cVelocity, cCircleCollider>(registry).each(
        [&](Entity entity,
            cTransform& transform,
            cVelocity& velocity,
            const cCircleCollider& collider) {
            if (collider.physical)
                push_mover(entity, transform, velocity, &collider);
        }
    );
    return movers;
}

void
resolveStaticPass(
    std::vector<detail::Mover>& movers,
    const std::vector<detail::ColliderShape>& static_shapes,
    float dt
) noexcept
{
    if (static_shapes.empty())
        return;

    for (detail::Mover& mover : movers) {
        detail::resolveAgainstStatic(mover, static_shapes, dt);
        mover.blocked_sides |= detail::detectTouchingStaticSides(
            detail::makeWorldShape(*mover.transform, mover.collider),
            static_shapes
        );
    }
}

} // namespace

void
CollisionSystem::fixedUpdate(ECSRegistry& registry, float dt)
{
    if (dt <= 0.0f)
        return;

    resetContacts(registry);

    std::vector<detail::ColliderShape> static_shapes =
        collectStaticShapes(registry);
    std::vector<detail::Mover> movers = collectMovers(registry);
    if (movers.empty())
        return;

    resolveStaticPass(movers, static_shapes, dt);

    constexpr int solver_iterations = 4;
    for (int iteration = 0; iteration < solver_iterations; ++iteration) {
        for (size_t i = 0; i < movers.size(); ++i) {
            for (size_t j = i + 1; j < movers.size(); ++j)
                detail::resolveDynamicPair(movers[i], movers[j], dt);
        }

        resolveStaticPass(movers, static_shapes, dt);
    }
}

} // namespace lili
