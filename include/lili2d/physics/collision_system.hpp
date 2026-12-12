#pragma once

#include "lili2d/physics/collision_rules.hpp"
namespace lili {

class ECSWorld;

class CollisionSystem
{
public:
    static void
    fixedUpdate(
        ECSWorld& registry,
        float dt,
        const CollisionRules* rules = nullptr
    );
};

} // namespace lili
