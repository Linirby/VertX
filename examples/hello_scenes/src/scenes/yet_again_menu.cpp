#include "yet_again_menu.hpp"

#include "another_menu.hpp"
#include "main_menu.hpp"
#include <lili2d/components/ui_layout.hpp>
#include <lili2d/entities/text.hpp>

using namespace lili;

YetAgainScene::YetAgainScene()
  : Scene("YetAgainMenu")
{
    ECSWorld& ecs_world = *getECSWorld();

    text = createText(
        ecs_world,
        "YetAgainMenu Scene",
        {
            .transform{ .scale = { 3.0f, 3.0f } },
            .render2d{ .render_pass = lili::RenderPass::UI },
        }
    );
    ecs_world.addComponents(
        text,
        cUILayout{
            .anchor = lili::Anchor::CENTER,
            .pivot = lili::Pivot::BOTTOM,
        }
    );

    info_text = createText(
        ecs_world,
        "J and L to change",
        {
            .transform{ .scale = { 2.0f, 2.0f } },
            .render2d{ .render_pass = lili::RenderPass::UI },
        }
    );
    ecs_world.addComponents(
        info_text,
        cUILayout{
            .anchor = lili::Anchor::CENTER,
            .pivot = lili::Pivot::TOP,
        }
    );
}

void
YetAgainScene::onEvent(const Event& event)
{
    if (event.type() == EventType::KEYBOARD) {
        KeyboardEvent kb = event.keyboard();
        if (kb.action == KeyAction::PRESSED && !kb.repeat) {
            if (kb.key == Key::ESCAPE)
                manager->pop();
            else if (kb.key == Key::L)
                manager->changeScene(std::make_unique<MainScene>());
            else if (kb.key == Key::J)
                manager->changeScene(std::make_unique<AnotherScene>());
        }
    }
}
