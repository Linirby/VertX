#include "game.hpp"
#include "nbody_system.hpp"

#include <lili2d/components/dynamic_body.hpp>
#include <lili2d/components/rect_collider.hpp>
#include <lili2d/components/render2d.hpp>
#include <lili2d/components/text.hpp>
#include <lili2d/components/transform.hpp>
#include <lili2d/components/ui_layout.hpp>
#include <lili2d/components/velocity.hpp>
#include <lili2d/core/action_map.hpp>
#include <lili2d/core/engine_config.hpp>
#include <lili2d/core/game.hpp>
#include <lili2d/ecs/ecs_registry.hpp>
#include <lili2d/ecs/ecs_view.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/entities/sprite.hpp>
#include <lili2d/entities/text.hpp>
#include <lili2d/geometry/vec2.hpp>
#include <lili2d/physics/aabb_collider.hpp>
#include <lili2d/render/gpu/pass_types.hpp>
#include <random>
#include <string>

using namespace lili;

namespace {

std::mt19937&
getRng()
{
    static std::random_device rd;
    static std::mt19937 gen(rd());
    return gen;
}

} // namespace

void
App::onInit()
{
    setTps(20.0f);
    getWindow()->setFullscreen(true);

    for (int i = 0; i < N_ENTITIES; ++i)
        spawnRandomBall();
    getRenderer()->setCamera(&cam);

    ActionMap& action_map = ActionMap::get();
    action_map.add("Up", { Key::W, Key::UP });
    action_map.add("Down", { Key::S, Key::DOWN });
    action_map.add("Left", { Key::A, Key::LEFT });
    action_map.add("Right", { Key::D, Key::RIGHT });
    action_map.add("Zoom", { Key::I });
    action_map.add("Dezoom", { Key::K });

    ECSRegistry& ecs_reg = getECSRegistry();
    intruction_text = createText(
        ecs_reg,
        "CAMERA Controls\n"
        "  WASD / ARROWS:            Move\n"
        "  I/K:               Zoom/Dezoom\n\n"
        "MAIN Controls\n"
        "  SPACEBAR:       Spawn new ball\n"
        "  BACKSPACE: Destroy random ball\n"
        "  M:       Toggle multithreading",
        {
            .transform = { .scale = lili::Vec2(3.0f, 3.0f) },
            .render2d = { .render_pass = lili::RenderLayer::UI },
        }
    );
    ecs_reg.addComponents(
        intruction_text,
        cUILayout{
            .offset = Vec2(-10.0f, -10.0f),
            .anchor = Anchor::BOTTOM_RIGHT,
            .pivot = Pivot::BOTTOM_RIGHT,
        }
    );

    info_text = createText(
        ecs_reg,
        "",
        {
            .transform = { .scale = lili::Vec2(3.0f, 3.0f) },
            .render2d = { .render_pass = lili::RenderLayer::UI },
            .text = { .capacity = 64 },
        }
    );
    ecs_reg.addComponents(
        info_text,
        cUILayout{
            .offset = Vec2(10.0f, -10.0f),
            .anchor = Anchor::BOTTOM_LEFT,
            .pivot = Pivot::BOTTOM_LEFT,
        }
    );
}

void
App::onEvent(const Event& event)
{
    Game::onEvent(event);

    if (event.type() == EventType::KEYBOARD) {
        KeyboardEvent kb = event.keyboard();
        if (kb.action == KeyAction::PRESSED) {
            if (kb.key == Key::ESCAPE)
                shutdown();
            else if (kb.key == Key::SPACE)
                spawnRandomBall();
            else if (kb.key == Key::BACKSPACE)
                destroyRandomBall();
            else if (kb.key == Key::M)
                toggleMultithreading();
        }
    }
}

void
App::onUpdate(float dt)
{
    Game::onUpdate(dt);

    ActionMap& action_map = ActionMap::get();
    Vec2 dir{};
    if (action_map.isHeld("Up"))
        dir.y -= 1.0f;
    if (action_map.isHeld("Down"))
        dir.y += 1.0f;
    if (action_map.isHeld("Left"))
        dir.x -= 1.0f;
    if (action_map.isHeld("Right"))
        dir.x += 1.0f;

    Vec2 cam_pos = cam.getPosition();
    cam_pos += dir * (100.0f * dt);
    cam.setPosition(cam_pos);

    float cam_zoom = cam.getZoom();
    if (action_map.isHeld("Zoom"))
        cam_zoom += dt;
    if (action_map.isHeld("Dezoom"))
        cam_zoom -= dt;
    cam.setZoom(cam_zoom);

    auto& ecs_reg = getECSRegistry();
    auto& string_arena = ecs_reg.getStringArena();
    auto& text = ecs_reg.getComponent<cText>(info_text);
    string_arena.formatAt(
        text,
        "ENTITIES: {}\n"
        "THREADS:  {}",
        spawned_entities.size(),
        getThreadPool()->getThreadCount()
    );
}

void
App::onFixedUpdate(float dt)
{
    Game::onFixedUpdate(dt);

    NBodySystem::fixedUpdate(getECSRegistry(), dt, getThreadPool());
}

void
App::spawnRandomBall()
{
    auto& gen = getRng();
    std::uniform_real_distribution<float> disPos(-1000.0f, 1000.0f);
    std::uniform_real_distribution<float> disScale(0.4f, 1.2f);
    std::uniform_real_distribution<float> disColor(0.2f, 1.0f);
    std::uniform_real_distribution<float> disVel(-10.0f, 10.0f);

    Vec2 pos = Vec2(disPos(gen), disPos(gen));
    float scale = disScale(gen);
    Vec4 color = Vec4(disColor(gen), disColor(gen), disColor(gen), 1.0f);
    Vec2 vel = Vec2(disVel(gen), disVel(gen));
    float mass = disScale(gen);

    ECSRegistry& registry = getECSRegistry();
    Entity ent = createSprite(
        registry,
        getRenderer(),
        "circle.png",
        {
            .transform{
                .pos = pos,
                .scale = { scale, scale },
            },
            .render2d{
                .color = color,
                .use_interpolation = true,
            },
        }
    );
    registry.addComponents(
        ent,
        cVelocity{ vel.x, vel.y },
        cDynamicBody{
            .damping = { 0.0f, 0.0f },
            .mass = mass,
        }
    );
    spawned_entities.push_back(ent);
}

void
App::destroyRandomBall()
{
    if (spawned_entities.empty())
        return;

    auto& gen = getRng();
    std::uniform_int_distribution<size_t> dis(0, spawned_entities.size() - 1);
    size_t index = dis(gen);
    Entity ent = spawned_entities[index];

    getECSRegistry().destroyEntity(ent);
    spawned_entities.erase(spawned_entities.begin() + index);
}

void
App::toggleMultithreading()
{
    EngineConfig current = getConfig();
    if (!had_multithreading) {
        EngineConfig new_config = current;
        new_config.thread_count_override = 0;
        configure(new_config);
        had_multithreading = true;
    } else {
        EngineConfig new_config = current;
        new_config.thread_count_override = 1;
        configure(new_config);
        had_multithreading = false;
    }
}
