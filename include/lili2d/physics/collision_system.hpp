#pragma once

#include "lili2d/physics/collision_rules.hpp"
#include <memory>

namespace lili {

namespace detail {

class RectTree;

} // namespace detail

class ECSWorld;

class CollisionSystem
{
public:
    CollisionSystem(float fat_margin = 8.0f);
    CollisionSystem(CollisionSystem&&) noexcept;
    ~CollisionSystem();
    CollisionSystem&
    operator=(CollisionSystem&&) noexcept;

    void
    fixedUpdate(
        ECSWorld& registry,
        float dt,
        const CollisionRules* rules = nullptr
    );

private:
    std::unique_ptr<detail::RectTree> static_rect_tree;
    std::unique_ptr<detail::RectTree> dynamic_rect_tree;
};

} // namespace lili
