#pragma once

#include "lili2d/geometry/rect_shape.hpp"

#include <concepts>
#include <cstdint>
#include <limits>
#include <vector>

namespace lili::detail {

inline constexpr uint32_t NULL_NODE = std::numeric_limits<uint32_t>::max();

struct RectNode
{
    RectShape rect{};
    uint32_t object_idx = NULL_NODE;
    uint32_t parent_idx = NULL_NODE;
    uint32_t child_a = NULL_NODE;
    uint32_t child_b = NULL_NODE;
    int32_t height = -1;
};

class RectTree
{
public:
    RectTree() = delete;

    explicit RectTree(float fat_margin = 0.0f) noexcept
      : fat_margin(fat_margin)
    {
    }

    [[nodiscard]] uint32_t
    insert(RectShape rect, uint32_t object_idx);

    void
    remove(uint32_t leaf_idx);

    bool
    update(uint32_t leaf_idx, RectShape new_rect);

    template<std::invocable<uint32_t> Fn>
    void
    query(RectShape area, Fn&& on_hit) const
    {
        if (root == NULL_NODE)
            return;

        std::vector<uint32_t> stack;
        stack.reserve(64);
        stack.push_back(root);

        while (!stack.empty()) {
            const uint32_t idx = stack.back();
            stack.pop_back();

            const RectNode& node = nodes[idx];
            if (!intersect(node.rect, area))
                continue;

            if (isLeaf(idx)) {
                on_hit(node.object_idx);
            } else {
                stack.push_back(node.child_a);
                stack.push_back(node.child_b);
            }
        }
    }

    void
    setObjectIdx(uint32_t leaf_idx, uint32_t object_idx)
    {
        nodes[leaf_idx].object_idx = object_idx;
    }

    void
    setFatMargin(float margin) noexcept
    {
        fat_margin = margin;
    }

    [[nodiscard]] bool
    isLeaf(uint32_t idx) const noexcept
    {
        return idx < nodes.size() && nodes[idx].height >= 0 &&
               nodes[idx].child_a == NULL_NODE;
    }

    void
    clear() noexcept;

    [[nodiscard]] bool
    empty() const noexcept
    {
        return root == NULL_NODE;
    }

private:
    [[nodiscard]] uint32_t
    findBestSibling(RectShape leaf_rect) const;

    void
    refitUpward(uint32_t idx) noexcept;

    [[nodiscard]] uint32_t
    balance(uint32_t idx) noexcept;

    std::vector<RectNode> nodes{};
    std::vector<uint32_t> free_slots{};
    uint32_t root = NULL_NODE;
    float fat_margin = 0.0f;
};

} // namespace lili::detail
