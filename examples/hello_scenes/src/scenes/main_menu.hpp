#pragma once

#include <lili2d/core/scene_manager.hpp>

class MainScene : public lili::Scene
{
public:
    explicit MainScene();

    void
    onEvent(const lili::Event& event) override;

private:
    lili::Entity text;
    lili::Entity info_text;
};
