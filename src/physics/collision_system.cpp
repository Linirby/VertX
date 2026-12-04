#include "lili2d/physics/collision_system.hpp"

#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/ecs/ecs_view.hpp"
#include "lili2d/physics/aabb_collider.hpp"
#include "physics/collision/narrowphase.hpp"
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

[[nodiscard]] std::vector<AABB2>
collectStaticRects(ECSRegistry& registry)
{
    std::vector<AABB2> static_rects;
    ECSView<cTransform, cRectCollider>(registry).each(
        [&](Entity entity,
            const cTransform& transform,
            const cRectCollider& collider) {
            if (collider.physical && !registry.hasComponent<cVelocity>(entity))
                static_rects.push_back(
                    detail::makeWorldAABB(transform, collider)
                );
        }
    );
    return static_rects;
}

[[nodiscard]] std::vector<detail::Mover>
collectMovers(ECSRegistry& registry)
{
    std::vector<detail::Mover> movers;
    ECSView<cTransform, cVelocity, cRectCollider>(registry).each(
        [&](Entity entity,
            cTransform& transform,
            cVelocity& velocity,
            const cRectCollider& collider) {
            if (!collider.physical)
                return;
            auto* body = registry.hasComponent<cDynamicBody>(entity)
                             ? &registry.getComponent<cDynamicBody>(entity)
                             : nullptr;
            movers.push_back(
                { &transform,
                  &velocity,
                  &collider,
                  body,
                  detail::BlockedSide::NONE }
            );
        }
    );
    return movers;
}

void
resolveStaticPass(
    std::vector<detail::Mover>& movers,
    const std::vector<AABB2>& static_rects,
    float dt
) noexcept
{
    if (static_rects.empty())
        return;

    for (detail::Mover& mover : movers) {
        detail::resolveAgainstStatic(mover, static_rects, dt);
        mover.blocked_sides |= detail::detectTouchingStaticSides(
            detail::makeWorldAABB(*mover.transform, *mover.collider),
            static_rects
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

    std::vector<AABB2> static_rects = collectStaticRects(registry);
    std::vector<detail::Mover> movers = collectMovers(registry);
    if (movers.empty())
        return;

    resolveStaticPass(movers, static_rects, dt);

    constexpr int solver_iterations = 4;
    for (int iteration = 0; iteration < solver_iterations; ++iteration) {
        for (size_t i = 0; i < movers.size(); ++i) {
            for (size_t j = i + 1; j < movers.size(); ++j)
                detail::resolveDynamicPair(movers[i], movers[j], dt);
        }

        resolveStaticPass(movers, static_rects, dt);
    }
}

} // namespace lili
