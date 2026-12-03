#pragma once

#include <lili2d/components/dynamic_body.hpp>
#include <lili2d/components/transform.hpp>
#include <lili2d/components/velocity.hpp>
#include <lili2d/core/thread_pool.hpp>
#include <lili2d/ecs/ecs_registry.hpp>
#include <lili2d/ecs/system.hpp>

namespace lili {

struct cTransform;
struct cVelocity;
struct cDynamicBody;

} // namespace lili

class NBodySystem : public lili::System<lili::cTransform, lili::cDynamicBody>
{
public:
    static void
    fixedUpdate(
        lili::ECSRegistry& registry,
        float dt,
        lili::ThreadPool* thread_pool
    )
    {
        NBodySystem sys;
        sys.setParallelThreshold(0);
        sys.run(registry, dt, thread_pool);
    }

private:
    const float G_FORCE = 500.0f;
    const float EPSILON = 10.0f;

    void
    updateEntity(
        lili::ECSRegistry& registry,
        lili::Entity entity,
        lili::cTransform& trans,
        lili::cDynamicBody& body,
        float dt
    ) override;
};
