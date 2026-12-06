#include "physics/collision/narrowphase/narrowphase_dispatch.hpp"
#include "physics/collision/narrowphase/narrowphase_aabb.hpp"
#include "physics/collision/narrowphase/narrowphase_circle.hpp"
#include "physics/collision/narrowphase/narrowphase_mixed.hpp"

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
    const ColliderShape& mover_shape,
    const std::vector<ColliderShape>& static_shapes
) noexcept
{
    uint8_t blocked = BlockedSide::NONE;
    for (const ColliderShape& wall : static_shapes) {
        blocked |= std::visit(
            [](const auto& mover, const auto& target) -> uint8_t {
                return detectTouchingSides(mover, target);
            },
            mover_shape,
            wall
        );
    }
    return blocked;
}

} // namespace lili::detail
