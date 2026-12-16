#include "lili2d/physics/collision_system.hpp"

#include "lili2d/components/circle_collider.hpp"
#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/ecs/ecs_view.hpp"
#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"
#include "lili2d/physics/collision_rules.hpp"
#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/rect_tree.hpp"
#include "physics/collision/solver.hpp"
#include "physics/collision/types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <variant>
#include <vector>

namespace lili {

namespace {

void
resetContacts(ECSWorld& registry)
{
    ECSView<cDynamicBody>(registry).each([](Entity, cDynamicBody& body) {
        body.contacts = {};
    });
}

[[nodiscard]] std::vector<detail::StaticCollider>
collectStaticColliders(ECSWorld& registry)
{
    std::vector<detail::StaticCollider> static_colliders;
    ECSView<cTransform, cRectCollider>(registry).each(
        [&](Entity entity,
            const cTransform& transform,
            const cRectCollider& collider) {
            if (collider.physical && !registry.hasComponent<cVelocity>(entity))
                static_colliders.emplace_back(
                    detail::StaticCollider{
                        .group = collider.group,
                        .entity = entity,
                        .shape = detail::makeWorldRect(transform, collider),
                    }
                );
        }
    );
    ECSView<cTransform, cCircleCollider>(registry).each(
        [&](Entity entity,
            const cTransform& transform,
            const cCircleCollider& collider) {
            if (collider.physical && !registry.hasComponent<cVelocity>(entity))
                static_colliders.emplace_back(
                    detail::StaticCollider{
                        .group = collider.group,
                        .entity = entity,
                        .shape = detail::makeWorldCircle(transform, collider),
                    }
                );
        }
    );
    return static_colliders;
}

[[nodiscard]] std::vector<detail::MovingCollider>
collectMovers(ECSWorld& registry)
{
    std::vector<detail::MovingCollider> movers;
    auto push_mover = [&](Entity entity,
                          cTransform& transform,
                          cVelocity& velocity,
                          detail::ColliderRef collider,
                          uint8_t collider_group) {
        auto* body = registry.hasComponent<cDynamicBody>(entity)
                         ? &registry.getComponent<cDynamicBody>(entity)
                         : nullptr;
        movers.push_back(
            {
                &transform,
                &velocity,
                collider,
                body,
                entity,
                collider_group,
                detail::BlockedSide::NONE,
            }
        );
    };

    ECSView<cTransform, cVelocity, cRectCollider>(registry).each(
        [&](Entity entity,
            cTransform& transform,
            cVelocity& velocity,
            const cRectCollider& collider) {
            if (collider.physical)
                push_mover(
                    entity, transform, velocity, &collider, collider.group
                );
        }
    );
    ECSView<cTransform, cVelocity, cCircleCollider>(registry).each(
        [&](Entity entity,
            cTransform& transform,
            cVelocity& velocity,
            const cCircleCollider& collider) {
            if (collider.physical)
                push_mover(
                    entity, transform, velocity, &collider, collider.group
                );
        }
    );
    return movers;
}

void
fillStaticRectTree(
    detail::RectTree* tree,
    const std::vector<detail::StaticCollider>& colliders
)
{
    if (colliders.empty())
        return;

    for (const auto& col : colliders) {
        std::visit(
            [&](const auto& shape) {
                RectShape bounding_rect;
                using ColliderT = std::decay_t<decltype(shape)>;
                if constexpr (std::is_same_v<ColliderT, RectShape>)
                    bounding_rect = shape;
                else if constexpr (std::is_same_v<ColliderT, CircleShape>)
                    bounding_rect = getRectShape(shape);
                (void)tree->insert(bounding_rect, col.entity);
            },
            col.shape
        );
    }
}

void
fillDynamicRectTree(
    detail::RectTree* tree,
    const std::vector<detail::MovingCollider>& movers
)
{
    if (movers.empty())
        return;

    for (const auto& mover : movers) {
        std::visit(
            [&](const auto& col) {
                RectShape bounding_rect;
                using ColliderT = std::decay_t<decltype(col)>;
                if constexpr (std::is_same_v<ColliderT, const cRectCollider*>)
                    bounding_rect =
                        detail::makeWorldRect(*mover.transform, *col);
                else if constexpr (
                    std::is_same_v<ColliderT, const cCircleCollider*>
                )
                    bounding_rect = getRectShape(
                        detail::makeWorldCircle(*mover.transform, *col)
                    );
                (void)tree->insert(bounding_rect, mover.entity);
            },
            mover.collider
        );
    }
}

void
resolveStaticPass(
    std::vector<detail::MovingCollider>& movers,
    const std::vector<detail::StaticCollider>& static_colliders,
    float dt,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
) noexcept
{
    if (static_colliders.empty())
        return;

    for (detail::MovingCollider& mover : movers) {
        detail::resolveAgainstStatic(
            mover, static_colliders, dt, rules, contexts
        );
        mover.blocked_sides |=
            detail::detectTouchingStaticSides(mover, static_colliders, rules);
    }
}

} // namespace

CollisionSystem::CollisionSystem(float fat_margin)
{
    static_rect_tree = std::make_unique<detail::RectTree>(0.0f);
    dynamic_rect_tree = std::make_unique<detail::RectTree>(fat_margin);
}

CollisionSystem::CollisionSystem(CollisionSystem&&) noexcept = default;
CollisionSystem::~CollisionSystem() = default;
CollisionSystem&
CollisionSystem::operator=(CollisionSystem&&) noexcept = default;

void
CollisionSystem::fixedUpdate(
    ECSWorld& registry,
    float dt,
    const CollisionRules* rules
)
{
    if (dt <= 0.0f)
        return;

    resetContacts(registry);

    std::vector<detail::StaticCollider> static_colliders =
        collectStaticColliders(registry);
    std::vector<detail::MovingCollider> movers = collectMovers(registry);

    if (static_rect_tree->empty())
        fillStaticRectTree(static_rect_tree.get(), static_colliders);
    if (dynamic_rect_tree->empty())
        fillDynamicRectTree(dynamic_rect_tree.get(), movers);

    std::vector<CollisionContext> contexts{};

    if (movers.empty())
        return;

    resolveStaticPass(movers, static_colliders, dt, rules, contexts);

    constexpr int solver_iterations = 4;
    for (int iteration = 0; iteration < solver_iterations; ++iteration) {
        for (size_t i = 0; i < movers.size(); ++i)
            for (size_t j = i + 1; j < movers.size(); ++j)
                detail::resolveDynamicPair(
                    movers[i], movers[j], dt, rules, contexts
                );

        resolveStaticPass(movers, static_colliders, dt, rules, contexts);
    }

    if (rules)
        for (const auto& ctx : contexts)
            rules->runCollisionCallbacks(ctx);
    contexts.clear();
}

} // namespace lili
