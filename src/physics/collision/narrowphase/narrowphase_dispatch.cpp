#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/narrowphase/narrowphase_aabb.hpp"
#include "physics/collision/narrowphase/narrowphase_circle.hpp"
#include "physics/collision/narrowphase/narrowphase_mixed.hpp"
#include "physics/collision/types.hpp"

namespace lili::detail {

OverlapHit
computeOverlap(
    const ColliderShape& shape_a,
    const ColliderShape& shape_b
) noexcept
{
    return std::visit(
        [](const auto& a, const auto& b) -> OverlapHit {
            return computeOverlap(a, b);
        },
        shape_a,
        shape_b
    );
}

SweepHit
sweepShape(
    const ColliderShape& moving_shape,
    Vec2 delta,
    const ColliderShape& target_shape
) noexcept
{
    return std::visit(
        [delta](const auto& moving, const auto& target) -> SweepHit {
            using MovingT = std::decay_t<decltype(moving)>;
            if constexpr (std::is_same_v<MovingT, RectShape>)
                return sweepRect(moving, delta, target);
            else
                return sweepCircle(moving, delta, target);
        },
        moving_shape,
        target_shape
    );
}

uint8_t
detectTouchingStaticSides(
    const MovingCollider& mover,
    const std::vector<StaticCollider>& static_colliders,
    const CollisionRules* rules
) noexcept
{
    uint8_t blocked = BlockedSide::NONE;
    for (const StaticCollider& static_col : static_colliders) {
        if (rules && !rules->canCollide(mover.group, static_col.group))
            continue;
        blocked |= std::visit(
            [](const auto& mover, const auto& target) -> uint8_t {
                return detectTouchingSides(mover, target);
            },
            detail::makeWorldShape(*mover.transform, mover.collider),
            static_col.shape
        );
    }
    return blocked;
}

} // namespace lili::detail
