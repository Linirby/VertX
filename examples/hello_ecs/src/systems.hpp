#pragma once

#include <lili2d/ecs/ecs_world.hpp>

namespace systems {

void
updateMovement(
    lili::ECSWorld& registry,
    float dt,
    float window_w,
    float window_h
);

} // namespace systems
