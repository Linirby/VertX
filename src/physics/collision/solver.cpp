#include "physics/collision/solver.hpp"

#include "lili2d/components/dynamic_body.hpp"
#include "lili2d/components/velocity.hpp"
#include "lili2d/physics/collision_rules.hpp"
#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/types.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace lili::detail {

namespace {

struct MassShares
{
    float a = 0.0f;
    float b = 0.0f;
};

[[nodiscard]] float
inverseMass(const cDynamicBody* body) noexcept
{
    return (body && body->mass > 0.0f) ? 1.0f / body->mass : 1.0f;
}

void
recordContact(cDynamicBody* body, Vec2 normal) noexcept
{
    if (!body)
        return;

    constexpr float contact_threshold = 0.5f;
    body->contacts.top |= normal.y > contact_threshold;
    body->contacts.bottom |= normal.y < -contact_threshold;
    body->contacts.left |= normal.x > contact_threshold;
    body->contacts.right |= normal.x < -contact_threshold;
}

[[nodiscard]] std::optional<MassShares>
computeMassShares(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    Vec2 push_normal
) noexcept
{
    bool a_blocked = isBlockedInDirection(mover_a.blocked_sides, push_normal);
    bool b_blocked = isBlockedInDirection(mover_b.blocked_sides, -push_normal);

    if (b_blocked)
        mover_a.blocked_sides |= sideInDirection(-push_normal);
    if (a_blocked)
        mover_b.blocked_sides |= sideInDirection(push_normal);

    float inv_mass_a = a_blocked ? 0.0f : inverseMass(mover_a.body);
    float inv_mass_b = b_blocked ? 0.0f : inverseMass(mover_b.body);
    float inv_mass_sum = inv_mass_a + inv_mass_b;
    if (inv_mass_sum <= 0.0f)
        return std::nullopt;

    return MassShares{ inv_mass_a / inv_mass_sum, inv_mass_b / inv_mass_sum };
}

[[nodiscard]] Vec2
computeTangentDampingDelta(
    Vec2 relative_velocity,
    Vec2 normal,
    Vec2 damping,
    float dt
) noexcept
{
    Vec2 delta{};
    if (damping.x <= 0.0f && damping.y <= 0.0f)
        return delta;

    Vec2 tangent(-normal.y, normal.x);
    float tangent_speed = relative_velocity.dot(tangent);
    if (damping.x > 0.0f) {
        float change_x = -tangent_speed * (1.0f - std::exp(-damping.x * dt));
        delta.x = tangent.x * change_x;
    }
    if (damping.y > 0.0f) {
        float change_y = -tangent_speed * (1.0f - std::exp(-damping.y * dt));
        delta.y = tangent.y * change_y;
    }
    return delta;
}

void
applyPairImpulse(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    Vec2 push_normal,
    float impulse_scale,
    MassShares shares
) noexcept
{
    Vec2 relative_velocity(
        mover_a.velocity->x - mover_b.velocity->x,
        mover_a.velocity->y - mover_b.velocity->y
    );
    float approach_speed = relative_velocity.dot(push_normal);
    if (approach_speed >= 0.0f)
        return;

    float velocity_change = -impulse_scale * approach_speed;
    mover_a.velocity->x += push_normal.x * (velocity_change * shares.a);
    mover_a.velocity->y += push_normal.y * (velocity_change * shares.a);
    mover_b.velocity->x -= push_normal.x * (velocity_change * shares.b);
    mover_b.velocity->y -= push_normal.y * (velocity_change * shares.b);
}

void
pushOutOverlappingStatic(
    MovingCollider& mover,
    const std::vector<StaticCollider>& static_colliders,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
) noexcept
{
    for (const StaticCollider& static_col : static_colliders) {
        if (rules && !rules->canCollide(mover.group, static_col.group))
            continue;
        ColliderShape mover_shape =
            makeWorldShape(*mover.transform, mover.collider);
        OverlapHit overlap = computeOverlap(mover_shape, static_col.shape);
        if (!overlap.hit)
            continue;

        mover.transform->pos += overlap.normal * overlap.depth;
        mover.blocked_sides |= sideInDirection(-overlap.normal);
        recordContact(mover.body, overlap.normal);

        contexts.push_back(
            CollisionContext{
                .entity_a = mover.entity,
                .entity_b = static_col.entity,
                .group_a = mover.group,
                .group_b = static_col.group,
            }
        );

        Vec2 velocity(mover.velocity->x, mover.velocity->y);
        float speed_along_normal = velocity.dot(overlap.normal);
        if (speed_along_normal < 0.0f) {
            velocity -= overlap.normal * speed_along_normal;
            mover.velocity->x = velocity.x;
            mover.velocity->y = velocity.y;
        }
    }
}

void
sweepAlongMovement(
    MovingCollider& mover,
    const std::vector<StaticCollider>& static_colliders,
    float dt,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
) noexcept
{
    for (int pass = 0; pass < 3; ++pass) {
        ColliderShape mover_shape =
            makeWorldShape(*mover.transform, mover.collider);
        Vec2 movement_delta = Vec2(mover.velocity->x, mover.velocity->y) * dt;

        SweepHit earliest_hit;
        const StaticCollider* earliest_static_col = nullptr;
        for (const StaticCollider& static_col : static_colliders) {
            if (rules && !rules->canCollide(mover.group, static_col.group))
                continue;
            SweepHit candidate =
                sweepShape(mover_shape, movement_delta, static_col.shape);
            if (candidate.hit &&
                candidate.hit_fraction < earliest_hit.hit_fraction) {
                earliest_hit = candidate;
                earliest_static_col = &static_col;
            }
        }
        if (!earliest_hit.hit)
            break;

        Vec2 velocity(mover.velocity->x, mover.velocity->y);
        float speed_along_normal = velocity.dot(earliest_hit.normal);
        if (speed_along_normal >= 0.0f)
            break;

        mover.blocked_sides |= sideInDirection(-earliest_hit.normal);
        recordContact(mover.body, earliest_hit.normal);

        if (earliest_static_col)
            contexts.push_back(
                CollisionContext{
                    .entity_a = mover.entity,
                    .entity_b = earliest_static_col->entity,
                    .group_a = mover.group,
                    .group_b = earliest_static_col->group,
                }
            );

        float bounciness = mover.body ? mover.body->bounciness : 0.0f;
        if (bounciness > 0.0f) {
            mover.transform->pos +=
                earliest_hit.normal *
                (speed_along_normal * dt * earliest_hit.hit_fraction);
            velocity -= earliest_hit.normal *
                        ((1.0f + bounciness) * speed_along_normal);
        } else {
            velocity -=
                earliest_hit.normal *
                (speed_along_normal * (1.0f - earliest_hit.hit_fraction));
        }

        if (mover.body) {
            velocity += computeTangentDampingDelta(
                velocity, earliest_hit.normal, mover.body->damping, dt
            );
        }

        mover.velocity->x = velocity.x;
        mover.velocity->y = velocity.y;
    }
}

[[nodiscard]] bool
resolveDynamicOverlap(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    const ColliderShape& shape_a,
    const ColliderShape& shape_b,
    std::vector<CollisionContext>& contexts
) noexcept
{
    OverlapHit overlap = computeOverlap(shape_a, shape_b);
    if (!overlap.hit)
        return false;

    recordContact(mover_a.body, overlap.normal);
    recordContact(mover_b.body, -overlap.normal);

    contexts.push_back(
        CollisionContext{
            .entity_a = mover_a.entity,
            .entity_b = mover_b.entity,
            .group_a = mover_a.group,
            .group_b = mover_b.group,
        }
    );

    auto shares = computeMassShares(mover_a, mover_b, overlap.normal);
    if (!shares)
        return true;

    mover_a.transform->pos += overlap.normal * (overlap.depth * shares->a);
    mover_b.transform->pos -= overlap.normal * (overlap.depth * shares->b);
    applyPairImpulse(mover_a, mover_b, overlap.normal, 1.0f, *shares);
    return true;
}

void
resolveDynamicSweep(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    const ColliderShape& shape_a,
    const ColliderShape& shape_b,
    float dt,
    std::vector<CollisionContext>& contexts
) noexcept
{
    Vec2 relative_velocity(
        mover_a.velocity->x - mover_b.velocity->x,
        mover_a.velocity->y - mover_b.velocity->y
    );
    SweepHit sweep_hit = sweepShape(shape_a, relative_velocity * dt, shape_b);
    if (!sweep_hit.hit || relative_velocity.dot(sweep_hit.normal) >= 0.0f)
        return;

    recordContact(mover_a.body, sweep_hit.normal);
    recordContact(mover_b.body, -sweep_hit.normal);

    contexts.push_back(
        CollisionContext{
            .entity_a = mover_a.entity,
            .entity_b = mover_b.entity,
            .group_a = mover_a.group,
            .group_b = mover_b.group,
        }
    );

    auto shares = computeMassShares(mover_a, mover_b, sweep_hit.normal);
    if (!shares)
        return;

    float bounciness = std::max(
        mover_a.body ? mover_a.body->bounciness : 0.0f,
        mover_b.body ? mover_b.body->bounciness : 0.0f
    );
    if (bounciness > 0.0f) {
        Vec2 velocity_a(mover_a.velocity->x, mover_a.velocity->y);
        Vec2 velocity_b(mover_b.velocity->x, mover_b.velocity->y);
        if (shares->a > 0.0f) {
            mover_a.transform->pos +=
                sweep_hit.normal * (velocity_a.dot(sweep_hit.normal) * dt *
                                    sweep_hit.hit_fraction);
        }
        if (shares->b > 0.0f) {
            mover_b.transform->pos +=
                sweep_hit.normal * (velocity_b.dot(sweep_hit.normal) * dt *
                                    sweep_hit.hit_fraction);
        }
    }

    float impulse_scale = (bounciness > 0.0f) ? (1.0f + bounciness)
                                              : (1.0f - sweep_hit.hit_fraction);
    applyPairImpulse(
        mover_a, mover_b, sweep_hit.normal, impulse_scale, *shares
    );

    Vec2 damping(
        std::max(
            mover_a.body ? mover_a.body->damping.x : 0.0f,
            mover_b.body ? mover_b.body->damping.x : 0.0f
        ),
        std::max(
            mover_a.body ? mover_a.body->damping.y : 0.0f,
            mover_b.body ? mover_b.body->damping.y : 0.0f
        )
    );
    Vec2 damping_delta = computeTangentDampingDelta(
        relative_velocity, sweep_hit.normal, damping, dt
    );
    mover_a.velocity->x += damping_delta.x * shares->a;
    mover_b.velocity->x -= damping_delta.x * shares->b;
    mover_a.velocity->y += damping_delta.y * shares->a;
    mover_b.velocity->y -= damping_delta.y * shares->b;
}

} // namespace

void
resolveAgainstStatic(
    MovingCollider& mover,
    const std::vector<StaticCollider>& static_colliders,
    float dt,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
) noexcept
{
    pushOutOverlappingStatic(mover, static_colliders, rules, contexts);
    sweepAlongMovement(mover, static_colliders, dt, rules, contexts);
}

void
resolveDynamicPair(
    MovingCollider& mover_a,
    MovingCollider& mover_b,
    float dt,
    const CollisionRules* rules,
    std::vector<CollisionContext>& contexts
) noexcept
{
    ColliderShape shape_a =
        makeWorldShape(*mover_a.transform, mover_a.collider);
    ColliderShape shape_b =
        makeWorldShape(*mover_b.transform, mover_b.collider);

    if (rules && !rules->canCollide(mover_a.group, mover_b.group))
        return;
    if (resolveDynamicOverlap(mover_a, mover_b, shape_a, shape_b, contexts))
        return;
    resolveDynamicSweep(mover_a, mover_b, shape_a, shape_b, dt, contexts);
}

} // namespace lili::detail
