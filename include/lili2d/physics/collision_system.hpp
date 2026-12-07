#pragma once

#include "lili2d/physics/collision_rules.hpp"
namespace lili {

class ECSRegistry;

class CollisionSystem
{
public:
    static void
    fixedUpdate(
        ECSRegistry& registry,
        float dt,
        const CollisionRules* rules = nullptr
    );
};

} // namespace lili
