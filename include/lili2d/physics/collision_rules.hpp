#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace lili {

inline constexpr size_t MAX_COLLISION_GROUPS = 64;

using CollisionGroup = uint8_t;

struct CollisionContext
{
    uint32_t entity_a = 0;
    uint32_t entity_b = 0;
    CollisionGroup group_a = 0;
    CollisionGroup group_b = 0;
};

class CollisionRules
{
public:
    using Callback = std::function<void(const CollisionContext&)>;

    CollisionRules();

    void
    setPair(
        CollisionGroup group_a,
        CollisionGroup group_b,
        bool can_collide,
        bool symmetric = true
    ) noexcept;
    void
    onCollision(
        CollisionGroup group_a,
        CollisionGroup group_b,
        Callback callback,
        bool symmetric = true
    );

    [[nodiscard]] bool
    canCollide(CollisionGroup group_a, CollisionGroup group_b) const noexcept;
    void
    runCollisionCallbacks(const CollisionContext& context) const;

private:
    template<typename T, uint8_t max>
    using Array2D = std::array<std::array<T, max>, max>;

    Array2D<bool, MAX_COLLISION_GROUPS> m_allowed{};
    Array2D<Callback, MAX_COLLISION_GROUPS> m_callbacks{};
};

} // namespace lili
