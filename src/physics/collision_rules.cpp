#include "lili2d/physics/collision_rules.hpp"
#include <utility>

namespace lili {

namespace {

[[nodiscard]] inline bool
isGroupsValid(CollisionGroup group_a, CollisionGroup group_b) noexcept
{
    return (group_a < MAX_COLLISION_GROUPS && group_b < MAX_COLLISION_GROUPS);
}

} // namespace

CollisionRules::CollisionRules()
{
    for (auto& row : m_allowed)
        row.fill(true);
}

void
CollisionRules::setPair(
    CollisionGroup group_a,
    CollisionGroup group_b,
    bool can_collide,
    bool symmetric
) noexcept
{
    if (!isGroupsValid(group_a, group_b))
        return;

    m_allowed[group_a][group_b] = can_collide;
    if (symmetric && group_a != group_b)
        m_allowed[group_b][group_a] = can_collide;
}

void
CollisionRules::onCollision(
    CollisionGroup group_a,
    CollisionGroup group_b,
    Callback callback,
    bool symmetric
)
{
    if (!isGroupsValid(group_a, group_b))
        return;

    if (symmetric && group_a != group_b)
        m_callbacks[group_b][group_a] = callback;
    m_callbacks[group_a][group_b] = std::move(callback);
}

bool
CollisionRules::canCollide(
    CollisionGroup group_a,
    CollisionGroup group_b
) const noexcept
{
    if (!isGroupsValid(group_a, group_b))
        return false;

    return m_allowed[group_a][group_b];
}

void
CollisionRules::runCollisionCallbacks(const CollisionContext& context) const
{
    if (!isGroupsValid(context.group_a, context.group_b))
        return;

    if (const auto& callback = m_callbacks[context.group_a][context.group_b])
        callback(context);
}

} // namespace lili
