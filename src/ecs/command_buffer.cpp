#include "lili2d/ecs/command_buffer.hpp"

namespace lili {

void
CommandBuffer::createEntity()
{
    commands.push_back([](ECSWorld& registry) {
        (void)registry.createEntity();
    });
}

void
CommandBuffer::destroyEntity(Entity entity)
{
    commands.push_back([entity](ECSWorld& registry) {
        registry.destroyEntity(entity);
    });
}

void
CommandBuffer::play(ECSWorld& registry)
{
    for (auto& command : commands)
        command(registry);
    commands.clear();
}

void
CommandBuffer::clear() noexcept
{
    commands.clear();
}

} // namespace lili
