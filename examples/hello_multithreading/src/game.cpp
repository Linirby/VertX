#include "game.hpp"

#include <iostream>
#include <lili2d/components/box_collider.hpp>
#include <lili2d/components/dynamic_body.hpp>
#include <lili2d/components/render2d.hpp>
#include <lili2d/components/transform.hpp>
#include <lili2d/components/velocity.hpp>
#include <lili2d/core/action_map.hpp>
#include <lili2d/core/engine_config.hpp>
#include <lili2d/core/game.hpp>
#include <lili2d/ecs/ecs_registry.hpp>
#include <lili2d/ecs/ecs_view.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/entities/sprite.hpp>
#include <lili2d/geometry/vec2.hpp>
#include <lili2d/physics/aabb_collider.hpp>
#include <random>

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

    std::cout << "Instructions\n"
              << "SPACE: Spawn a new random ball entity\n"
              << "BACKSPACE: Destroy a random ball entity\n"
              << "M: Toggle Multithreading\n";
    getRenderer()->setCamera(&cam);

    ActionMap& action_map = ActionMap::get();
    action_map.add("Up", { Key::W, Key::UP });
    action_map.add("Down", { Key::S, Key::DOWN });
    action_map.add("Left", { Key::A, Key::LEFT });
    action_map.add("Right", { Key::D, Key::RIGHT });
    action_map.add("Zoom", { Key::I }, { MouseButton::LEFT });
    action_map.add("Dezoom", { Key::K }, { MouseButton::RIGHT });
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
            std::cout << "Total entities: " << spawned_entities.size() << "\n";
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
}

void
App::spawnRandomBall()
{
    auto& gen = getRng();
    Window* window = getWindow();
    std::uniform_real_distribution<float> disX(
        50.0f, static_cast<float>(window->getWidth()) - 50.0f
    );
    std::uniform_real_distribution<float> disY(
        50.0f, static_cast<float>(window->getHeight()) - 50.0f
    );
    std::uniform_real_distribution<float> disVel(-200.0f, 200.0f);
    std::uniform_real_distribution<float> disScale(0.4f, 1.2f);
    std::uniform_real_distribution<float> disColor(0.2f, 1.0f);

    Vec2 pos(disX(gen), disY(gen));
    Vec2 vel(disVel(gen), disVel(gen));
    float scale = disScale(gen);
    Vec4 color(disColor(gen), disColor(gen), disColor(gen), 1.0f);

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
    auto render_size = registry.getComponent<cRender2D>(ent).size;
    registry.addComponents(
        ent,
        cVelocity{ vel.x, vel.y },
        cDynamicBody{
            .damping = { 0.0f, 0.0f },
            .mass = 0.5f,
        },
        cBoxCollider{ .size = render_size }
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
        std::cout << ">> MULTITHREADING: ON\n"
                  << "   THREAD COUNT: " << getThreadPool()->getThreadCount();
        had_multithreading = true;
    } else {
        EngineConfig new_config = current;
        new_config.thread_count_override = 1;
        configure(new_config);
        std::cout << ">> MULTITHREADING: OFF\n"
                  << "   THREAD COUNT: " << getThreadPool()->getThreadCount();
        had_multithreading = false;
    }
}
