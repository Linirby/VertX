#include "nbody_system.hpp"

#include <cmath>
#include <lili2d/components/dynamic_body.hpp>
#include <lili2d/components/transform.hpp>
#include <lili2d/components/velocity.hpp>
#include <lili2d/ecs/ecs_view.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/geometry/vec2.hpp>

void
NBodySystem::updateEntity(
    lili::ECSRegistry& registry,
    lili::Entity entity,
    lili::cTransform& trans,
    lili::cDynamicBody& body,
    [[maybe_unused]] float dt
)
{
    auto compute = [&](lili::Entity o_entity,
                       lili::cTransform& o_trans,
                       lili::cDynamicBody& o_body) {
        if (entity == o_entity)
            return;
        lili::Vec2 dir = o_trans.pos - trans.pos;
        float length_sq = dir.x * dir.x + dir.y * dir.y;
        float inv_length = 1.0f / std::sqrt(length_sq + EPSILON * EPSILON);
        float inv_length3 = inv_length * inv_length * inv_length;
        body.force += dir * G_FORCE * body.mass * o_body.mass * inv_length3;
    };
    auto view = lili::ECSView<lili::cTransform, lili::cDynamicBody>(registry);
    view.each(compute);
}
