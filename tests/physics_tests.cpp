#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "lili2d/components/circle_collider.hpp"
#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/rect_collider.hpp"
#include "lili2d/components/transform.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/ecs/ecs_world.hpp"
#include "lili2d/physics.hpp"

using namespace lili;

TEST_CASE("CollisionSystem Dynamic vs Static", "[physics][collision]")
{
    ECSWorld registry;
    constexpr float dt = 0.1f;

    // Static floor: centered at (0, 100), size (200, 20) -> top surface at y =
    // 90
    Entity floor = registry.createEntity();
    registry.addComponents(
        floor,
        cTransform{ .pos = { 0.0f, 100.0f } },
        cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 200.0f, 20.0f } }
    );

    SECTION("Landing on floor stops flush and sets bottom contact")
    {
        // Player 20x20 centered at (0, 75) -> bottom at y = 85 (5 px above
        // floor)
        Entity player = registry.createEntity();
        registry.addComponents(
            player,
            cTransform{ .pos = { 0.0f, 75.0f } },
            cVelocity{
                .x = 0.0f,
                .y = 100.0f,
            }, // delta.y = 10 px -> hits at t = 0.5
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 20.0f } },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(player);
        const auto& body = registry.getComponent<cDynamicBody>(player);

        // Bottom should sit flush on y = 90 -> center at y = 80
        CHECK(trans.pos.y == Catch::Approx(80.0f));
        CHECK(body.contacts.bottom);
        CHECK_FALSE(body.contacts.top);
        CHECK_FALSE(body.contacts.left);
        CHECK_FALSE(body.contacts.right);
    }

    SECTION("High-speed projectile does not tunnel through thin wall")
    {
        // Thin wall: centered at (50, 0), size (4, 100) -> left face at x = 48
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 50.0f, 0.0f } },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 4.0f, 100.0f } }
        );

        // Fast 10x10 box at x = 0 moving +2000 px/s (delta.x = 200 px!)
        Entity bullet = registry.createEntity();
        registry.addComponents(
            bullet,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 2000.0f, .y = 0.0f },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 10.0f, 10.0f } }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(bullet);
        // Right face touches wall left face (x = 48) -> center at x = 43
        CHECK(trans.pos.x == Catch::Approx(43.0f));
    }

    SECTION("Diagonal movement into floor+wall corner resolves both axes")
    {
        // Right wall: centered at (60, 0), size (20, 200) -> left face at x =
        // 50
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 60.0f, 0.0f } },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 200.0f } }
        );

        // 20x20 box at (32, 75): 8 px from wall, 5 px from floor
        Entity player = registry.createEntity();
        registry.addComponents(
            player,
            cTransform{ .pos = { 32.0f, 75.0f } },
            cVelocity{ .x = 100.0f, .y = 100.0f }, // delta = (10, 10)
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 20.0f } },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(player);
        const auto& body = registry.getComponent<cDynamicBody>(player);

        CHECK(trans.pos.x == Catch::Approx(40.0f));
        CHECK(trans.pos.y == Catch::Approx(80.0f));
        CHECK(body.contacts.bottom);
        CHECK(body.contacts.right);
        CHECK_FALSE(body.contacts.top);
        CHECK_FALSE(body.contacts.left);
    }

    SECTION(
        "Diagonal movement into ceiling+left wall sets top and left contacts"
    )
    {
        // Ceiling: centered at (0, 0), size (200, 20) -> bottom face at y = 10
        Entity ceiling = registry.createEntity();
        registry.addComponents(
            ceiling,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 200.0f, 20.0f } }
        );
        // Left wall: centered at (-60, 0), size (20, 200) -> right face at x =
        // -50
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { -60.0f, 0.0f } },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 200.0f } }
        );

        // 20x20 box at (-32, 25): 8 px from left wall, 5 px from ceiling
        Entity player = registry.createEntity();
        registry.addComponents(
            player,
            cTransform{ .pos = { -32.0f, 25.0f } },
            cVelocity{ .x = -100.0f, .y = -100.0f },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 20.0f } },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(player);
        const auto& body = registry.getComponent<cDynamicBody>(player);

        CHECK(trans.pos.x == Catch::Approx(-40.0f));
        CHECK(trans.pos.y == Catch::Approx(20.0f));
        CHECK(body.contacts.top);
        CHECK(body.contacts.left);
        CHECK_FALSE(body.contacts.bottom);
        CHECK_FALSE(body.contacts.right);
    }

    SECTION("Overlap fallback pushes out already-overlapping box")
    {
        // 20x20 box at (0, 84) -> bottom at 94 (4 px inside floor top at 90)
        Entity player = registry.createEntity();
        registry.addComponents(
            player,
            cTransform{ .pos = { 0.0f, 84.0f } },
            cVelocity{ .x = 0.0f, .y = 50.0f },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 20.0f } },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(player);
        const auto& body = registry.getComponent<cDynamicBody>(player);

        CHECK(trans.pos.y == Catch::Approx(80.0f));
        CHECK(body.contacts.bottom);
    }

    SECTION("Bounciness reflects velocity off floor")
    {
        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 75.0f } },
            cVelocity{ .x = 0.0f, .y = 100.0f },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 20.0f, 20.0f } },
            cDynamicBody{ .bounciness = 0.5f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        const auto& vel = registry.getComponent<cVelocity>(ball);
        CHECK(vel.y == Catch::Approx(-50.0f));
    }

    SECTION("Non-physical trigger does not block movement")
    {
        Entity trigger = registry.createEntity();
        registry.addComponents(
            trigger,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cRectCollider{
                .offset = { 0.0f, 0.0f },
                .size = { 10.0f, 100.0f },
                .physical = false,
            }
        );

        Entity mover = registry.createEntity();
        registry.addComponents(
            mover,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 500.0f, .y = 0.0f },
            cRectCollider{ .offset = { 0.0f, 0.0f }, .size = { 10.0f, 10.0f } }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(mover);
        CHECK(trans.pos.x == Catch::Approx(50.0f));
    }
}

TEST_CASE("CollisionSystem Dynamic vs Dynamic", "[physics][collision]")
{
    ECSWorld registry;
    constexpr float dt = 0.1f;

    SECTION("Elastic head-on collision swaps equal-mass velocities")
    {
        Entity a = registry.createEntity();
        Entity b = registry.createEntity();
        registry.addComponents(
            a,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );
        registry.addComponents(
            b,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cVelocity{ .x = -100.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        CHECK(registry.getComponent<cVelocity>(a).x == Catch::Approx(-100.0f));
        CHECK(registry.getComponent<cVelocity>(b).x == Catch::Approx(100.0f));
    }

    SECTION("Inelastic collision lands flush and transfers momentum")
    {
        // A at x=0 moving +100 (delta=10), B at x=15 stationary -> 5px gap ->
        // t=0.5
        Entity a = registry.createEntity();
        Entity b = registry.createEntity();
        registry.addComponents(
            a,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .bounciness = 0.0f, .mass = 10.0f }
        );
        registry.addComponents(
            b,
            cTransform{ .pos = { 15.0f, 0.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .bounciness = 0.0f, .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& ta = registry.getComponent<cTransform>(a);
        const auto& tb = registry.getComponent<cTransform>(b);
        CHECK((tb.pos.x - ta.pos.x) == Catch::Approx(10.0f));
        CHECK(registry.getComponent<cVelocity>(b).x > 0.0f);
    }

    SECTION("Mass-weighted overlap pushes lighter body further")
    {
        Entity light = registry.createEntity();
        Entity heavy = registry.createEntity();
        registry.addComponents(
            light,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 1.0f }
        );
        registry.addComponents(
            heavy,
            cTransform{ .pos = { 6.0f, 0.0f } }, // 4px overlap
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 3.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        // inv_light = 1, inv_heavy = 1/3 -> 75% push on light (-3px), 25% on
        // heavy (+1px)
        CHECK(
            registry.getComponent<cTransform>(light).pos.x ==
            Catch::Approx(-3.0f)
        );
        CHECK(
            registry.getComponent<cTransform>(heavy).pos.x ==
            Catch::Approx(7.0f)
        );
    }

    SECTION(
        "Landing on top of another dynamic body sets opposite vertical contacts"
    )
    {
        Entity top = registry.createEntity();
        Entity bottom = registry.createEntity();
        registry.addComponents(
            top,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 0.0f, .y = 100.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );
        registry.addComponents(
            bottom,
            cTransform{ .pos = { 0.0f, 15.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        const auto& top_contacts =
            registry.getComponent<cDynamicBody>(top).contacts;
        const auto& bottom_contacts =
            registry.getComponent<cDynamicBody>(bottom).contacts;

        CHECK(top_contacts.bottom);
        CHECK_FALSE(top_contacts.top);
        CHECK(bottom_contacts.top);
        CHECK_FALSE(bottom_contacts.bottom);
    }

    SECTION(
        "Horizontal dynamic collision sets opposite left and right contacts"
    )
    {
        Entity left_body = registry.createEntity();
        Entity right_body = registry.createEntity();
        registry.addComponents(
            left_body,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );
        registry.addComponents(
            right_body,
            cTransform{ .pos = { 15.0f, 0.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        const auto& left_contacts =
            registry.getComponent<cDynamicBody>(left_body).contacts;
        const auto& right_contacts =
            registry.getComponent<cDynamicBody>(right_body).contacts;

        CHECK(left_contacts.right);
        CHECK_FALSE(left_contacts.left);
        CHECK(right_contacts.left);
        CHECK_FALSE(right_contacts.right);
    }

    SECTION("Dynamic push cannot shove another body through a static wall")
    {
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 30.0f, 0.0f } },
            cRectCollider{ .size = { 10.0f, 100.0f } } // left face at x = 25
        );

        Entity pusher = registry.createEntity();
        Entity boxed = registry.createEntity();
        registry.addComponents(
            pusher,
            cTransform{ .pos = { 5.0f, 0.0f } },
            cVelocity{ .x = 200.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );
        registry.addComponents(
            boxed,
            cTransform{
                .pos = { 20.0f, 0.0f } }, // right face already at x = 25
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& pusher_pos = registry.getComponent<cTransform>(pusher).pos;
        const auto& boxed_pos = registry.getComponent<cTransform>(boxed).pos;
        CHECK(boxed_pos.x <= 20.0f + 1e-4f);
        CHECK(pusher_pos.x <= boxed_pos.x - 10.0f + 1e-4f);
    }

    SECTION("Heavy body cannot enter lighter body pinned in a corner")
    {
        // Right wall: left face at x = 25; bottom wall: top face at y = 25
        Entity right_wall = registry.createEntity();
        registry.addComponents(
            right_wall,
            cTransform{ .pos = { 30.0f, 0.0f } },
            cRectCollider{ .size = { 10.0f, 100.0f } }
        );
        Entity bottom_wall = registry.createEntity();
        registry.addComponents(
            bottom_wall,
            cTransform{ .pos = { 0.0f, 30.0f } },
            cRectCollider{ .size = { 100.0f, 10.0f } }
        );

        // Light body already stuck in bottom-right corner at (20, 20)
        Entity cornered = registry.createEntity();
        registry.addComponents(
            cornered,
            cTransform{ .pos = { 20.0f, 20.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 1.0f }
        );

        // Heavy body pushing diagonally toward cornered body over many ticks
        Entity pusher = registry.createEntity();
        registry.addComponents(
            pusher,
            cTransform{ .pos = { 5.0f, 20.0f } },
            cVelocity{ .x = 200.0f, .y = 200.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );

        for (int tick = 0; tick < 20; ++tick) {
            auto& vel = registry.getComponent<cVelocity>(pusher);
            vel.x = 200.0f;
            vel.y = 200.0f;

            CollisionSystem().fixedUpdate(registry, dt);
            MovementSystem::fixedUpdate(registry, dt, nullptr);

            const auto& pusher_pos =
                registry.getComponent<cTransform>(pusher).pos;
            const auto& cornered_pos =
                registry.getComponent<cTransform>(cornered).pos;

            CHECK(cornered_pos.x <= 20.0f + 1e-3f);
            CHECK(cornered_pos.y <= 20.0f + 1e-3f);
            CHECK(pusher_pos.x <= cornered_pos.x - 10.0f + 1e-3f);
            CHECK(pusher_pos.y <= 20.0f + 1e-3f);
        }
    }

    SECTION("Chain of dynamic bodies pinned against a wall does not overlap")
    {
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 40.0f, 0.0f } },
            cRectCollider{ .size = { 10.0f, 100.0f } } // left face at x = 35
        );

        Entity body_a = registry.createEntity();
        Entity body_b = registry.createEntity();
        Entity body_c = registry.createEntity();
        registry.addComponents(
            body_a,
            cTransform{ .pos = { 5.0f, 0.0f } },
            cVelocity{ .x = 200.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 10.0f }
        );
        registry.addComponents(
            body_b,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 1.0f }
        );
        registry.addComponents(
            body_c,
            cTransform{
                .pos = { 30.0f, 0.0f } }, // flush against wall at x = 35
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .mass = 1.0f }
        );

        for (int tick = 0; tick < 10; ++tick) {
            registry.getComponent<cVelocity>(body_a).x = 200.0f;
            CollisionSystem().fixedUpdate(registry, dt);
            MovementSystem::fixedUpdate(registry, dt, nullptr);

            float ax = registry.getComponent<cTransform>(body_a).pos.x;
            float bx = registry.getComponent<cTransform>(body_b).pos.x;
            float cx = registry.getComponent<cTransform>(body_c).pos.x;

            CHECK(cx <= 30.0f + 1e-3f);
            CHECK(bx <= cx - 10.0f + 1e-3f);
            CHECK(ax <= bx - 10.0f + 1e-3f);
        }
    }
}

TEST_CASE("CollisionSystem Circle Colliders", "[physics][collision][circle]")
{
    ECSWorld registry;
    constexpr float dt = 0.1f;

    SECTION("Circle landing on static rect floor stops flush and sets bottom")
    {
        // Floor top at y = 90
        Entity floor = registry.createEntity();
        registry.addComponents(
            floor,
            cTransform{ .pos = { 0.0f, 100.0f } },
            cRectCollider{ .size = { 200.0f, 20.0f } }
        );

        // Circle r=10 at y=75 -> bottom at y=85 (5 px above floor), dy = 10 px
        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 75.0f } },
            cVelocity{ .x = 0.0f, .y = 100.0f },
            cCircleCollider{ .radius = 10.0f },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& trans = registry.getComponent<cTransform>(ball);
        const auto& body = registry.getComponent<cDynamicBody>(ball);

        CHECK(trans.pos.y == Catch::Approx(80.0f));
        CHECK(body.contacts.bottom);
        CHECK_FALSE(body.contacts.top);
        CHECK_FALSE(body.contacts.left);
        CHECK_FALSE(body.contacts.right);
    }

    SECTION("High-speed circle does not tunnel through thin static wall")
    {
        // Thin wall: left face at x = 48
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 50.0f, 0.0f } },
            cRectCollider{ .size = { 4.0f, 100.0f } }
        );

        Entity bullet = registry.createEntity();
        registry.addComponents(
            bullet,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 2000.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        // Rightmost point touches x = 48 -> center at x = 43
        CHECK(
            registry.getComponent<cTransform>(bullet).pos.x ==
            Catch::Approx(43.0f)
        );
    }

    SECTION("Circle hitting static rect corner bounces diagonally")
    {
        // Box covering [10, 30] x [10, 30] -> top-left corner at (10, 10)
        Entity box = registry.createEntity();
        registry.addComponents(
            box,
            cTransform{ .pos = { 20.0f, 20.0f } },
            cRectCollider{ .size = { 20.0f, 20.0f } }
        );

        // Circle r=5 approaching corner (10, 10) head-on along 45 deg diagonal
        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 100.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .bounciness = 1.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        const auto& vel = registry.getComponent<cVelocity>(ball);
        CHECK(vel.x == Catch::Approx(-100.0f));
        CHECK(vel.y == Catch::Approx(-100.0f));
    }

    SECTION("Circle overlapping static rect is pushed out cleanly")
    {
        // Floor top at y = 90
        Entity floor = registry.createEntity();
        registry.addComponents(
            floor,
            cTransform{ .pos = { 0.0f, 100.0f } },
            cRectCollider{ .size = { 200.0f, 20.0f } }
        );

        // Circle r=10 with center inside floor at y=93 -> nearest edge is top
        // at y=90 (dist=3), so push up by 10+3=13 -> center at y=80
        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 93.0f } },
            cVelocity{ .x = 0.0f, .y = 50.0f },
            cCircleCollider{ .radius = 10.0f },
            cDynamicBody{}
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        CHECK(
            registry.getComponent<cTransform>(ball).pos.y ==
            Catch::Approx(80.0f)
        );
        CHECK(registry.getComponent<cDynamicBody>(ball).contacts.bottom);
    }

    SECTION("Dynamic circle bounces off static circle")
    {
        Entity bumper = registry.createEntity();
        registry.addComponents(
            bumper,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cCircleCollider{ .radius = 5.0f }
        );

        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 200.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .bounciness = 1.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        const auto& vel = registry.getComponent<cVelocity>(ball);
        CHECK(vel.x == Catch::Approx(-200.0f));
        CHECK(registry.getComponent<cDynamicBody>(ball).contacts.right);
    }

    SECTION("Non-physical circle trigger does not block movement")
    {
        Entity trigger = registry.createEntity();
        registry.addComponents(
            trigger,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cCircleCollider{ .radius = 10.0f, .physical = false }
        );

        Entity ball = registry.createEntity();
        registry.addComponents(
            ball,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 500.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        CHECK(
            registry.getComponent<cTransform>(ball).pos.x ==
            Catch::Approx(50.0f)
        );
    }

    SECTION("Dynamic circle vs dynamic circle elastic collision swaps velocity")
    {
        Entity a = registry.createEntity();
        Entity b = registry.createEntity();
        registry.addComponents(
            a,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );
        registry.addComponents(
            b,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cVelocity{ .x = -100.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        CHECK(registry.getComponent<cVelocity>(a).x == Catch::Approx(-100.0f));
        CHECK(registry.getComponent<cVelocity>(b).x == Catch::Approx(100.0f));
    }

    SECTION("Dynamic circle vs dynamic rect elastic collision swaps velocity")
    {
        Entity rect = registry.createEntity();
        Entity ball = registry.createEntity();
        registry.addComponents(
            rect,
            cTransform{ .pos = { 0.0f, 0.0f } },
            cVelocity{ .x = 100.0f, .y = 0.0f },
            cRectCollider{ .size = { 10.0f, 10.0f } },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );
        registry.addComponents(
            ball,
            cTransform{ .pos = { 20.0f, 0.0f } },
            cVelocity{ .x = -100.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .bounciness = 1.0f, .mass = 10.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);

        CHECK(
            registry.getComponent<cVelocity>(rect).x == Catch::Approx(-100.0f)
        );
        CHECK(
            registry.getComponent<cVelocity>(ball).x == Catch::Approx(100.0f)
        );
    }

    SECTION(
        "Dynamic circle pinned against static wall cannot be shoved through"
    )
    {
        Entity wall = registry.createEntity();
        registry.addComponents(
            wall,
            cTransform{ .pos = { 30.0f, 0.0f } },
            cRectCollider{ .size = { 10.0f, 100.0f } } // left face at x = 25
        );

        Entity pusher = registry.createEntity();
        Entity pinned = registry.createEntity();
        registry.addComponents(
            pusher,
            cTransform{ .pos = { 5.0f, 0.0f } },
            cVelocity{ .x = 200.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .mass = 10.0f }
        );
        registry.addComponents(
            pinned,
            cTransform{ .pos = { 20.0f, 0.0f } }, // right edge flush at x = 25
            cVelocity{ .x = 0.0f, .y = 0.0f },
            cCircleCollider{ .radius = 5.0f },
            cDynamicBody{ .mass = 1.0f }
        );

        CollisionSystem().fixedUpdate(registry, dt);
        MovementSystem::fixedUpdate(registry, dt, nullptr);

        const auto& pusher_pos = registry.getComponent<cTransform>(pusher).pos;
        const auto& pinned_pos = registry.getComponent<cTransform>(pinned).pos;
        CHECK(pinned_pos.x <= 20.0f + 1e-4f);
        CHECK(pusher_pos.x <= pinned_pos.x - 10.0f + 1e-4f);
    }
}
