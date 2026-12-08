#pragma once

#include <lili2d/core/game.hpp>
#include <lili2d/core/mouse.hpp>
#include <lili2d/ecs/entity.hpp>
#include <lili2d/geometry/vec2.hpp>
#include <lili2d/physics/collision_rules.hpp>
#include <lili2d/render/common/camera.hpp>

struct cControllable
{};

struct cDraggable
{};

class Game : public lili::Game
{
public:
    Game()
      : lili::Game("hello_physics - Lili2D", 800, 600)
    {
        this->getWindow()->setResizable(true);
    }

private:
    lili::Vec2 start_impulse_pos = { 0.0f, 0.0f };

    lili::Mouse mouse;
    lili::Camera camera;

    void
    onInit() override;
    void
    onEvent(const lili::Event& event) override;
    void
    onUpdate(float dt) override;

    void
    resetMovers();
};
