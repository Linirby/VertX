#pragma once

#include <lili2d/core/game.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/render/common/camera.hpp>
class App : public lili::Game
{
public:
    App()
      : Game("hello_multithreading - Lili2D", 800, 600)
    {
    }
    ~App() override = default;

    void
    onInit() override;
    void
    onEvent(const lili::Event& event) override;
    void
    onUpdate(float dt) override;
    void
    onFixedUpdate(float dt) override;

private:
    static constexpr int N_ENTITIES = 500;

    bool had_multithreading = true;
    std::vector<lili::Entity> spawned_entities;
    lili::Camera cam;
    lili::Entity intruction_text;
    lili::Entity info_text;

    void
    spawnRandomBall();
    void
    destroyRandomBall();
    void
    toggleMultithreading();
};
