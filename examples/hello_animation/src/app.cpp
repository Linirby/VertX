#include "app.hpp"

#include <lili2d/components/ui_layout.hpp>
#include <lili2d/core/asset_manager.hpp>
#include <lili2d/entities/animated_sprite.hpp>
#include <lili2d/render/common/animation_registry.hpp>
#include <lili2d/render/common/atlas_map.hpp>

using namespace lili;

App::App()
  : Game("hello_animation - Lili2D", 400, 400)
{
    setTps(20.0f);
    getWindow()->setResizable(true);
}

void
App::onInit()
{
    Assets::setHotReload(true);

    Renderer* renderer = getRenderer();
    ECSWorld& ecs_world = getECSWorld();
    auto& anim_reg = AnimationRegistry::getInstance();

    AtlasMap* head_atlas =
        Assets::loadAtlas("head_atlas", renderer, "head_animation.png", 8, 1);
    anim_reg.add("head", Animation(head_atlas->getSliceUVs(0, 8)));

    head_sprite = createAnimatedSprite(
        ecs_world,
        "head",
        {
            .transform{ .scale = Vec2(15.0f, 15.0f) },
            .render2d{ .render_pass = lili::RenderPass::UI },
            .animation{ .frame_time = 0.15f },
        }
    );
    ecs_world.addComponents(
        head_sprite,
        cUILayout{
            .anchor = lili::Anchor::BOTTOM,
            .pivot = lili::Pivot::BOTTOM,
        }
    );
}

void
App::onEvent(const Event& event)
{
    Game::onEvent(event);

    if (event.type() == EventType::KEYBOARD) {
        KeyboardEvent kb = event.keyboard();
        if (event.keyJustPressed(kb) && kb.key == Key::ESCAPE)
            shutdown();
    }
}
