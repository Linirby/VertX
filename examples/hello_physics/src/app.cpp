#include "app.hpp"

#include <cstdint>
#include <lili2d/components/circle_collider.hpp>
#include <lili2d/components/dynamic_body.hpp>
#include <lili2d/components/rect_collider.hpp>
#include <lili2d/components/render2d.hpp>
#include <lili2d/components/transform.hpp>
#include <lili2d/components/ui_layout.hpp>
#include <lili2d/components/velocity.hpp>
#include <lili2d/core/action_map.hpp>
#include <lili2d/core/event.hpp>
#include <lili2d/core/game.hpp>
#include <lili2d/core/keys.hpp>
#include <lili2d/core/mouse.hpp>
#include <lili2d/ecs/ecs_world.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/entities/circle.hpp>
#include <lili2d/entities/rect.hpp>
#include <lili2d/entities/text.hpp>
#include <lili2d/geometry/vec2.hpp>
#include <lili2d/geometry/vec4.hpp>
#include <lili2d/physics/collision_rules.hpp>
#include <lili2d/render/gpu/pass_types.hpp>
#include <vector>

namespace {

enum Groups : uint8_t
{
    DEFAULT = 0,
    PLAYER = 1,
    GREEN_BOX = 2,
    BLUE_BOX = 3,
};

void
createEntities(lili::ECSWorld& ecs_world, lili::Vec2 win_size)
{
    lili::Entity tmp = 0;

    // Red movable circle
    tmp = lili::createCircle(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(-100.0f, 0.0f), },
            .render2d = {
                .color = lili::Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                .use_interpolation = true,
            },
            .circle = { .radius = 25.0f, },
        }
    );
    ecs_world.addComponents(
        tmp,
        lili::cVelocity{},
        lili::cDynamicBody{ .damping = { 3.0f, 3.0f } },
        lili::cCircleCollider{
            .radius = 25.0f,
            .group = PLAYER,
        },
        cControllable{}
    );

    // Blue box
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(100.0f, 100.0f), },
            .render2d = {
                .color = lili::Vec4(0.0f, 0.0f, 1.0f, 1.0f),
                .size = lili::Vec2(50.0f, 50.0f),
                .use_interpolation = true,
            },
        }
    );
    ecs_world.addComponents(
        tmp,
        lili::cVelocity{},
        lili::cDynamicBody{ .damping = { 3.0f, 3.0f }, .mass = 3.0f },
        lili::cRectCollider{
            .size = lili::Vec2(50.0f, 50.0f),
            .group = BLUE_BOX,
        },
        cDraggable{}
    );

    // Green box
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(100.0f, -100.0f), },
            .render2d = {
                .color = lili::Vec4(0.0f, 1.0f, 0.0f, 0.6f),
                .size = lili::Vec2(50.0f, 50.0f),
                .use_interpolation = true,
            },
        }
    );
    ecs_world.addComponents(
        tmp,
        lili::cVelocity{},
        lili::cDynamicBody{ .damping = { 3.0f, 3.0f }, .mass = 3.0f },
        lili::cRectCollider{
            .size = lili::Vec2(50.0f, 50.0f),
            .group = GREEN_BOX,
        }
    );

    // 4 Walls
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(0.0f, win_size.y * 0.5f), },
            .render2d = { .size = lili::Vec2(win_size.x, 50.0f), },
        }
    );
    ecs_world.addComponents(
        tmp, lili::cRectCollider{ .size = lili::Vec2(win_size.x, 50.0f) }
    );
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(0.0f, win_size.y * -0.5f) },
            .render2d = { .size = lili::Vec2(win_size.x, 50.0f) },
        }
    );
    ecs_world.addComponents(
        tmp, lili::cRectCollider{ .size = lili::Vec2(win_size.x, 50.0f) }
    );
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(win_size.x * -0.5f, 0.0f), },
            .render2d = { .size = lili::Vec2(50.0f, win_size.y), },
        }
    );
    ecs_world.addComponents(
        tmp, lili::cRectCollider{ .size = lili::Vec2(50.0f, win_size.y) }
    );
    tmp = lili::createRect(
        ecs_world,
        {
            .transform = { .pos = lili::Vec2(win_size.x * 0.5f, 0.0f), },
            .render2d = {
                .size = lili::Vec2(50.0f, win_size.y),
            },
        }
    );
    ecs_world.addComponents(
        tmp, lili::cRectCollider{ .size = lili::Vec2(50.0f, win_size.y) }
    );

    // Instruction text
    tmp = lili::createText(
        ecs_world,
        "LMB/RMB + DRAG: move blue\n"
        "WASD / ARROWS:  move white\n"
        "R:              reset\n\n"

        "Green can destroy wall\n"
        "(push it with the blue box)",
        {
            .transform = {
                .pos = lili::Vec2(0.0f, -win_size.y * 0.5f + 110.0f),
                .scale = lili::Vec2(3.0f, 3.0f),
            },
            .render2d = {
                .color = lili::Vec4(1.0f, 1.0f, 1.0f, 0.5f),
                .layer = -1.0f,
            },
        }
    );
}

void
applyImpulsions(
    lili::ECSWorld& ecs_world,
    lili::Vec2& direction,
    const std::vector<lili::Entity>& entities
)
{
    for (auto& entity : entities)
        if (ecs_world.hasComponent<lili::cDynamicBody>(entity)) {
            auto& body = ecs_world.getComponent<lili::cDynamicBody>(entity);
            body.impulse = -direction.normalized() * direction.length() * 10.0f;
        }
}

void
applyForces(
    lili::ECSWorld& ecs_world,
    lili::Vec2& dir,
    const std::vector<lili::Entity>& entities
)
{
    for (auto& entity : entities)
        if (ecs_world.hasComponent<lili::cDynamicBody>(entity)) {
            auto& body = ecs_world.getComponent<lili::cDynamicBody>(entity);
            body.force = dir.normalized() * 1500.0f;
        }
}

} // namespace

void
Game::onInit()
{
    auto& actions = lili::ActionMap::get();
    actions.add(
        "impulse_drag",
        { lili::Key::SPACE },
        { lili::MouseButton::LEFT, lili::MouseButton::RIGHT }
    );
    actions.add("move_left", { lili::Key::LEFT, lili::Key::A });
    actions.add("move_right", { lili::Key::RIGHT, lili::Key::D });
    actions.add("move_up", { lili::Key::UP, lili::Key::W });
    actions.add("move_down", { lili::Key::DOWN, lili::Key::S });

    lili::ECSWorld& ecs_world = getECSWorld();
    createEntities(ecs_world, getWindow()->getSize());

    auto* rules = getCollisionRules();
    rules->setPair(PLAYER, GREEN_BOX, false); // remove collision
    rules->onCollision(
        GREEN_BOX,
        DEFAULT,
        [&ecs_world]([[maybe_unused]] const lili::CollisionContext& context) {
            if (ecs_world.isValid(context.entity_b))
                ecs_world.destroyEntity(context.entity_b);
        }
    );

    getRenderer()->setCamera(&camera);
}

void
Game::onEvent(const lili::Event& event)
{
    lili::Game::onEvent(event);

    if (event.type() == lili::EventType::KEYBOARD) {
        lili::KeyboardEvent kb_ev = event.keyboard();
        if (event.keyJustPressed(kb_ev)) {
            if (kb_ev.key == lili::Key::ESCAPE)
                shutdown();
            if (kb_ev.key == lili::Key::R)
                resetMovers();
        }
    }
}

void
Game::onUpdate(float dt)
{
    lili::Game::onUpdate(dt);

    lili::ECSWorld& ecs_world = getECSWorld();

    auto& control_entities = ecs_world.getPool<cControllable>().getEntities();
    auto& drag_entities = ecs_world.getPool<cDraggable>().getEntities();

    auto& actions = lili::ActionMap::get();
    mouse.update();
    lili::Vec2 dir(0.0f, 0.0f);

    if (actions.isJustPressed("impulse_drag"))
        start_impulse_pos = mouse.getPos();
    else if (actions.isJustReleased("impulse_drag")) {
        lili::Vec2 end_impulse_pos = mouse.getPos();
        dir = end_impulse_pos - start_impulse_pos;
        applyImpulsions(ecs_world, dir, drag_entities);
    } else {
        if (actions.isHeld("move_left"))
            dir.x += -1.0f;
        if (actions.isHeld("move_right"))
            dir.x += 1.0f;
        if (actions.isHeld("move_up"))
            dir.y += -1.0f;
        if (actions.isHeld("move_down"))
            dir.y += 1.0f;
    }
    applyForces(ecs_world, dir, control_entities);
}

void
Game::resetMovers()
{
    lili::ECSWorld& ecs_world = getECSWorld();
    for (auto& entity : ecs_world.getEntities())
        ecs_world.destroyEntity(entity);
    createEntities(ecs_world, getWindow()->getSize());
}
