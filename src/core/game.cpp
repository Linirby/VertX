#include "lili2d/core/game.hpp"

#include "lili2d/core/action_map.hpp"
#include "lili2d/core/asset_manager.hpp"
#include "lili2d/core/event.hpp"
#include "lili2d/core/game_config.hpp"
#include "lili2d/core/keys.hpp"
#include "lili2d/core/scene_manager.hpp"
#include "lili2d/core/thread_pool.hpp"
#include "lili2d/core/window.hpp"
#include "lili2d/ecs/ecs_world.hpp"
#include "lili2d/physics/collision_rules.hpp"
#include "lili2d/physics/collision_system.hpp"
#include "lili2d/physics/dynamic_body_system.hpp"
#include "lili2d/physics/movement_system.hpp"
#include "lili2d/render/2d/render2d_system.hpp"
#include "lili2d/render/2d/ui_layout_system.hpp"
#include "lili2d/render/common/animation_system.hpp"
#include "lili2d/render/renderer.hpp"
#include <memory>

namespace lili {

void
Game::updateSystems(ECSWorld& ecs_world, float dt)
{
    UILayoutSystem::update(
        ecs_world,
        window->getSize(),
        thread_pool.get(),
        renderer->getDefaultFont()
    );
    AnimationSystem::update(ecs_world, dt, thread_pool.get());
}

void
Game::fixedUpdateSystems(ECSWorld& ecs_world, float dt)
{
    DynamicBodySystem::fixedUpdate(ecs_world, dt, thread_pool.get());
    collision_sys->fixedUpdate(ecs_world, dt, collision_rules.get());
    MovementSystem::fixedUpdate(ecs_world, dt, thread_pool.get());
}

void
Game::renderSystems(ECSWorld& ecs_world, float alpha)
{
    Render2DSystem::render(
        ecs_world,
        *dynamic_batch,
        renderer->getTheWhitePixel(),
        renderer->getDefaultFont(),
        alpha
    );
}

Game::Game(
    const std::string& title,
    int width,
    int height,
    const EngineConfig& engine_config
)
{
    window = std::make_unique<Window>(title, width, height);

    GameConfig& config = GameConfig::get();
    config.setWindowSize(this, width, height);
    config.setWindowFullscreen(this, config.isWindowFullscreen());
    config.setWindowResizable(this, config.isWindowResizable());
    config.setWindowBorderless(this, config.isWindowBorderless());
    config.setRelativeMouseMode(this, config.isRelativeMouseMode());

    SDL_GPUPresentMode preferred_present_mode = SDL_GPU_PRESENTMODE_MAILBOX;
    if (engine_config.profile == PerformanceProfile::YES)
        preferred_present_mode = engine_config.potato_present_mode;

    renderer = std::make_unique<Renderer>(window.get(), preferred_present_mode);
    this->engine_config = engine_config;
    clock.setMaxFps(engine_config.max_fps);
    config.updateMaxFps(engine_config.max_fps);
    thread_pool = std::make_unique<ThreadPool>(engine_config);
    dynamic_batch =
        std::make_unique<lili::DynamicBatch>(getRenderer(), nullptr);
    ecs_world = std::make_unique<ECSWorld>();
    scene_manager = std::make_unique<SceneManager>();
    collision_rules = std::make_unique<CollisionRules>();
    collision_sys = std::make_unique<CollisionSystem>(8.0f);
}

Game::~Game()
{
    AssetManager::clear();
}

void
Game::run()
{
    onInit();
    running = true;
    clock.reset();

    while (running) {
        Event event;
        while (event.poll()) {
            if (event.type() == EventType::QUIT)
                running = false;
            onEvent(event);
        }

        onUpdate(clock.getDt());
        AssetManager::checkHotReload();

        while (clock.step())
            onFixedUpdate(clock.getFixedDt());

        if (renderer->beginFrame()) {
            onRender(clock.getAlpha());
            renderer->endFrame();
        }

        clock.update();
        clock.limitFps();
    }
    onExit();
}

void
Game::configure(const EngineConfig& new_config)
{
    this->engine_config = new_config;
    clock.setMaxFps(engine_config.max_fps);
    GameConfig::get().updateMaxFps(engine_config.max_fps);

    SDL_GPUPresentMode present_mode = SDL_GPU_PRESENTMODE_MAILBOX;
    if (engine_config.profile == PerformanceProfile::YES)
        present_mode = engine_config.potato_present_mode;
    if (renderer)
        renderer->setPresentMode(present_mode);

    thread_pool = std::make_unique<ThreadPool>(engine_config);
}

void
Game::onEvent(const Event& event)
{
    if (!scene_manager->empty())
        scene_manager->handleEvents(event);

    if (event.type() == lili::EventType::WINDOW) {
        lili::GameConfig& conf = lili::GameConfig::get();
        lili::WindowEvent win_event = event.window();
        switch (win_event.type) {
            case lili::WindowEventType::WINDOW_RESIZED:
            case lili::WindowEventType::WINDOW_PIXEL_SIZE_CHANGED:
                conf.updateWindowSize(win_event.data1, win_event.data2);
                break;
            case lili::WindowEventType::WINDOW_ENTER_FULLSCREEN:
                conf.setWindowFullscreen(this, true);
                break;
            case lili::WindowEventType::WINDOW_LEAVE_FULLSCREEN:
                conf.setWindowFullscreen(this, false);
                break;
            default:
                break;
        }
    } else if (event.type() == lili::EventType::KEYBOARD) {
        lili::KeyboardEvent kb = event.keyboard();
        if (kb.action == lili::KeyAction::PRESSED && kb.key == Key::F11) {
            lili::GameConfig& conf = lili::GameConfig::get();
            conf.setWindowFullscreen(this, !conf.isWindowFullscreen());
        }
    }
}

void
Game::onUpdate(float dt)
{
    if (!scene_manager->empty())
        scene_manager->update(dt);

    ActionMap::get().update();

    if (auto* scene = scene_manager->current())
        if (auto* scene_ecs_world = scene->getECSWorld())
            updateSystems(*scene_ecs_world, dt);

    updateSystems(*ecs_world, dt);
}

void
Game::onFixedUpdate(float dt)
{
    if (!scene_manager->empty())
        scene_manager->fixedUpdate(dt);

    if (auto* scene = scene_manager->current())
        if (auto* scene_ecs_world = scene->getECSWorld())
            fixedUpdateSystems(*scene_ecs_world, dt);

    fixedUpdateSystems(*ecs_world, dt);
}

void
Game::onRender(float alpha)
{
    if (!scene_manager->empty())
        scene_manager->render(alpha);

    if (Scene* scene = scene_manager->current())
        if (ECSWorld* scene_ecs_world = scene->getECSWorld())
            renderSystems(*scene_ecs_world, alpha);

    renderSystems(*ecs_world, alpha);
}

} // namespace lili
