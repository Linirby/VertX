#pragma once

#include "lili2d/ecs/entity.hpp"
#include "lili2d/physics/collision_rules.hpp"
#include <cstdint>
#include <limits>
#include <memory>
#include <unordered_map>

namespace lili {

namespace detail {

class RectTree;

} // namespace detail

class ECSWorld;

struct LeafTracker
{
    uint32_t leaf_idx = std::numeric_limits<uint32_t>::max();
    uint64_t last_seen_tick = 0;
};

/// @brief Physics system that resolves 2D box collisions each fixed tick.
class CollisionSystem
{
public:
    CollisionSystem(float fat_margin = 8.0f);
    CollisionSystem(CollisionSystem&&) noexcept;
    ~CollisionSystem();
    CollisionSystem&
    operator=(CollisionSystem&&) noexcept;

    void
    setFatMargin(float margin) noexcept;
    void
    fixedUpdate(
        ECSWorld& registry,
        float dt,
        const CollisionRules* rules = nullptr
    );

private:
    uint64_t current_tick = 0;
    std::unordered_map<Entity, LeafTracker> static_tracker_map;
    std::unordered_map<Entity, LeafTracker> dynamic_tracker_map;
    std::unique_ptr<detail::RectTree> static_rect_tree;
    std::unique_ptr<detail::RectTree> dynamic_rect_tree;
};

} // namespace lili
