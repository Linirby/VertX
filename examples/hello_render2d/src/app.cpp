#include "app.hpp"

#include "rng_helper.hpp"
#include <lili2d/components/ui_layout.hpp>
#include <lili2d/entities/circle.hpp>
#include <lili2d/entities/line.hpp>
#include <lili2d/entities/rect.hpp>
#include <lili2d/entities/sprite.hpp>
#include <lili2d/entities/text.hpp>

using namespace lili;

void
App::addBaguette(ECSWorld& registry, Renderer* renderer, Vec2 pos)
{
    Entity e = createSprite(
        registry,
        renderer,
        "baguette.jpg",
        {
            .transform{
                .pos = pos,
                .scale = Vec2(0.5f, 0.5f),
            },
        }
    );
    spawned.push_back(e);
}

void
App::addRect(
    ECSWorld& registry,
    Vec2 pos,
    Vec2 size,
    Vec4 color,
    bool hollow,
    float thickness
)
{
    Entity e = createRect(
        registry,
        {
            .transform{
                .pos = pos,
            },
            .render2d{
                .color = color,
                .size = size,
            },
            .rect{
                .thickness = thickness,
                .hollow = hollow,
            },
        }
    );
    spawned.push_back(e);
}

void
App::addCircle(
    ECSWorld& registry,
    Vec2 pos,
    float radius,
    Vec4 color,
    bool hollow,
    float thickness
)
{
    Entity e = createCircle(
        registry,
        {
            .transform{
                .pos = pos,
            },
            .render2d{
                .color = color,
            },
            .circle{
                .radius = radius,
                .thickness = thickness,
                .hollow = hollow,
            },
        }
    );
    spawned.push_back(e);
}

void
App::addLine(
    ECSWorld& registry,
    Vec2 start_pos,
    Vec2 end_pos,
    float thickness,
    Vec4 color
)
{
    Entity e = createLine(
        registry,
        {
            .transform{
                .pos = start_pos,
            },
            .render2d{
                .color = color,
            },
            .line{
                .dxy = end_pos - start_pos,
                .thickness = thickness,
            },
        }
    );
    spawned.push_back(e);
}

void
App::popLast(ECSWorld& registry)
{
    if (!spawned.empty()) {
        Entity last = spawned.back();
        spawned.pop_back();
        registry.destroyEntity(last);
    }
}

void
App::onInit()
{
    ECSWorld& ecs_world = getECSWorld();
    instructions_text = createText(
        ecs_world,
        "Key 1 to 4: Create renderable entity | Backspace: Remove last entity",
        {
            .transform{ .scale = { 2.0f, 2.0f } },
            .render2d{ .render_pass = lili::RenderPass::UI },
        }
    );
    ecs_world.addComponents(
        instructions_text,
        cUILayout{
            .offset = { 0.0f, 10.0f },
            .anchor = lili::Anchor::TOP,
            .pivot = lili::Pivot::TOP,
        }
    );
}

void
App::onEvent(const Event& event)
{
    Game::onEvent(event);

    ECSWorld& registry = getECSWorld();
    Renderer* renderer = getRenderer();
    Vec2 window_size = getWindow()->getSize();

    if (event.type() == EventType::KEYBOARD) {
        KeyboardEvent kb_ev = event.keyboard();
        if (event.keyJustPressed(kb_ev)) {
            if (kb_ev.key == Key::ESCAPE)
                shutdown();
            else if (kb_ev.key == Key::NUM_1)
                addBaguette(registry, renderer, rng::pos(window_size));
            else if (kb_ev.key == Key::NUM_2)
                addRect(
                    registry,
                    rng::pos(window_size),
                    rng::size(),
                    rng::color(),
                    rng::hollow(),
                    rng::thickness()
                );
            else if (kb_ev.key == Key::NUM_3)
                addCircle(
                    registry,
                    rng::pos(window_size),
                    rng::radius(),
                    rng::color(),
                    rng::hollow(),
                    rng::thickness()
                );
            else if (kb_ev.key == Key::NUM_4)
                addLine(
                    registry,
                    rng::pos(window_size),
                    rng::pos(window_size),
                    rng::thickness(),
                    rng::color()
                );
            else if (kb_ev.key == Key::BACKSPACE)
                popLast(registry);
        }
    }
}
