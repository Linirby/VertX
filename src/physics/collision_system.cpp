#include "lili2d/physics/collision_system.hpp"

#include "lili2d/components/circle_collider.hpp"
#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/ecs/ecs_view.hpp"
#include "lili2d/ecs/entity.hpp"
#include "lili2d/geometry/circle_shape.hpp"
#include "lili2d/geometry/rect_shape.hpp"
#include "lili2d/geometry/vec2.hpp"
#include "lili2d/physics/collision_rules.hpp"
#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/rect_tree.hpp"
#include "physics/collision/solver.hpp"
#include "physics/collision/types.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <unordered_map>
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

[[nodiscard]] RectShape
getBoundingRect(const detail::ColliderShape& col_shape)
{
    return std::visit(
        [&](const auto& shape) -> RectShape {
            using ColliderT = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<ColliderT, RectShape>)
                return shape;
            else
                return getRectShape(shape);
        },
        col_shape
    );
}

[[nodiscard]] RectShape
getBoundingRect(cTransform transform, const detail::ColliderRef& col_ref)
{
    return std::visit(
        [&](const auto& col) -> RectShape {
            using ColliderT = std::decay_t<decltype(col)>;
            if constexpr (std::is_same_v<ColliderT, const cRectCollider*>)
                return detail::makeWorldRect(transform, *col);
            else
                return getRectShape(detail::makeWorldCircle(transform, *col));
        },
        col_ref
    );
}

[[nodiscard]] RectShape
makeSweptBounds(const detail::MovingCollider& mover, float dt) noexcept
{
    RectShape start = getBoundingRect(*mover.transform, mover.collider);
    Vec2 delta = Vec2(mover.velocity->x, mover.velocity->y) * dt;
    constexpr float pad = detail::TOUCH_EPSILON * 10;
    return RectShape
    {
        .min = {
            std::min(start.min.x, start.min.x + delta.x) - pad,
            std::min(start.min.y, start.min.y + delta.y) - pad,
        },
        .max = {
            std::max(start.max.x, start.max.x + delta.x) + pad,
            std::max(start.max.y, start.max.y + delta.y) + pad,
        },
    };
}

void
syncNode(
    detail::RectTree* tree,
    std::unordered_map<Entity, LeafTracker>& tracker_map,
    uint32_t entity,
    uint32_t object_idx,
    RectShape new_rect,
    uint64_t cur_tick
)
{
    if (!tracker_map.contains(entity)) {
        uint32_t leaf_idx = tree->insert(new_rect, object_idx);
        tracker_map.emplace(
            entity,
            LeafTracker{
                .leaf_idx = leaf_idx,
                .last_seen_tick = cur_tick,
            }
        );
        return;
    }
    LeafTracker& tracker = tracker_map.at(entity);
    tree->update(tracker.leaf_idx, new_rect);
    tree->setObjectIdx(tracker.leaf_idx, object_idx);
    tracker.last_seen_tick = cur_tick;
}

void
syncStaticRectTree(
    detail::RectTree* tree,
    std::unordered_map<Entity, LeafTracker>& static_tracker_map,
    const std::vector<detail::StaticCollider>& colliders,
    uint64_t current_tick
)
{
    for (uint32_t i = 0; i < colliders.size(); ++i) {
        RectShape rect = getBoundingRect(colliders[i].shape);
        syncNode(
            tree, static_tracker_map, colliders[i].entity, i, rect, current_tick
        );
    }
}

void
syncDynamicRectTree(
    detail::RectTree* tree,
    std::unordered_map<Entity, LeafTracker>& dynamic_tracker_map,
    const std::vector<detail::MovingCollider>& movers,
    uint64_t current_tick,
    float dt
)
{
    for (uint32_t i = 0; i < movers.size(); ++i) {
        RectShape rect = makeSweptBounds(movers[i], dt);
        syncNode(
            tree, dynamic_tracker_map, movers[i].entity, i, rect, current_tick
        );
    }
}

void
resolveStaticPass(
    std::vector<detail::MovingCollider>& movers,
    const detail::RectTree* static_rect_tree,
    const std::vector<detail::StaticCollider>& static_colliders,
    float dt,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
)
{
    if (static_colliders.empty())
        return;

    std::vector<detail::StaticCollider> nearby_statics;
    for (detail::MovingCollider& mover : movers) {
        nearby_statics.clear();
        RectShape query_box = makeSweptBounds(mover, dt);
        static_rect_tree->query(query_box, [&](uint32_t static_idx) {
            nearby_statics.push_back(static_colliders[static_idx]);
        });

        if (nearby_statics.empty())
            continue;

        detail::resolveAgainstStatic(
            mover, nearby_statics, dt, rules, contexts
        );
        mover.blocked_sides |=
            detail::detectTouchingStaticSides(mover, nearby_statics, rules);
    }
}

void
removeDeadLeaves(
    detail::RectTree* tree,
    std::unordered_map<Entity, LeafTracker>& tracker_map,
    uint64_t current_tick
)
{
    for (auto it = tracker_map.begin(); it != tracker_map.end();) {
        if (it->second.last_seen_tick != current_tick) {
            tree->remove(it->second.leaf_idx);
            it = tracker_map.erase(it);
        } else
            ++it;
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
CollisionSystem::setFatMargin(float margin) noexcept
{
    static_rect_tree->setFatMargin(margin);
    dynamic_rect_tree->setFatMargin(margin);
}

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

    current_tick++;

    syncStaticRectTree(
        static_rect_tree.get(),
        static_tracker_map,
        static_colliders,
        current_tick
    );
    syncDynamicRectTree(
        dynamic_rect_tree.get(), dynamic_tracker_map, movers, current_tick, dt
    );

    removeDeadLeaves(static_rect_tree.get(), static_tracker_map, current_tick);
    removeDeadLeaves(
        dynamic_rect_tree.get(), dynamic_tracker_map, current_tick
    );

    std::vector<CollisionContext> contexts{};

    if (movers.empty())
        return;

    resolveStaticPass(
        movers, static_rect_tree.get(), static_colliders, dt, rules, contexts
    );

    std::vector<std::pair<size_t, size_t>> dynamic_pairs;
    for (size_t i = 0; i < movers.size(); ++i) {
        RectShape query_box = makeSweptBounds(movers[i], dt);
        dynamic_rect_tree->query(query_box, [&](uint32_t obj_idx) {
            if (obj_idx <= i)
                return;
            dynamic_pairs.emplace_back(i, obj_idx);
        });
    }

    constexpr int solver_iterations = 4;
    for (int iteration = 0; iteration < solver_iterations; ++iteration) {
        for (auto [i, j] : dynamic_pairs)
            detail::resolveDynamicPair(
                movers[i], movers[j], dt, rules, contexts
            );
        resolveStaticPass(
            movers,
            static_rect_tree.get(),
            static_colliders,
            dt,
            rules,
            contexts
        );
    }

    if (rules)
        for (const auto& ctx : contexts)
            rules->runCollisionCallbacks(ctx);
    contexts.clear();
}

} // namespace lili
