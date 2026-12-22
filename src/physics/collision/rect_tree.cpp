#include "physics/collision/rect_tree.hpp"

#include <algorithm>
#include <cassert>
#include <limits>
#include <queue>
#include <vector>

namespace lili::detail {

namespace {

[[nodiscard]] RectShape
unionRect(RectShape a, RectShape b) noexcept
{
    return RectShape{
        .min = { std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y) },
        .max = { std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y) },
    };
}

[[nodiscard]] float
rectPerimeter(RectShape r) noexcept
{
    return 2.0f * ((r.max.x - r.min.x) + (r.max.y - r.min.y));
}

[[nodiscard]] RectShape
fattenRect(RectShape r, float margin) noexcept
{
    Vec2 pad{ margin, margin };
    return RectShape{ .min = r.min - pad, .max = r.max + pad };
}

[[nodiscard]] bool
exactMatch(RectShape a, RectShape b) noexcept
{
    return a.min.x == b.min.x && a.min.y == b.min.y && a.max.x == b.max.x &&
           a.max.y == b.max.y;
}

struct SiblingCandidate
{
    float inherited_cost = 0.0f;
    uint32_t idx = NULL_NODE;

    [[nodiscard]] bool
    operator>(const SiblingCandidate& other) const noexcept
    {
        return inherited_cost > other.inherited_cost;
    }
};

} // namespace

uint32_t
RectTree::insert(RectShape rect, uint32_t object_idx)
{
    auto take_slot = [&](const RectNode& node) -> uint32_t {
        if (!free_slots.empty()) {
            const uint32_t idx = free_slots.back();
            free_slots.pop_back();
            nodes[idx] = node;
            return idx;
        }
        const uint32_t idx = static_cast<uint32_t>(nodes.size());
        nodes.push_back(node);
        return idx;
    };

    const RectShape fat_rect = fattenRect(rect, fat_margin);
    const uint32_t leaf_idx = take_slot(
        RectNode{
            .rect = fat_rect,
            .object_idx = object_idx,
            .parent_idx = NULL_NODE,
            .child_a = NULL_NODE,
            .child_b = NULL_NODE,
            .height = 0,
        }
    );

    if (root == NULL_NODE) {
        root = leaf_idx;
        return leaf_idx;
    }

    const uint32_t sibling = findBestSibling(fat_rect);
    const uint32_t old_parent = nodes[sibling].parent_idx;
    const RectShape sibling_rect = nodes[sibling].rect;
    const int32_t sibling_height = nodes[sibling].height;

    const uint32_t new_parent = take_slot(
        RectNode{
            .rect = unionRect(fat_rect, sibling_rect),
            .object_idx = NULL_NODE,
            .parent_idx = old_parent,
            .child_a = sibling,
            .child_b = leaf_idx,
            .height = sibling_height + 1,
        }
    );

    if (old_parent != NULL_NODE) {
        if (nodes[old_parent].child_a == sibling)
            nodes[old_parent].child_a = new_parent;
        else
            nodes[old_parent].child_b = new_parent;
    } else
        root = new_parent;

    nodes[sibling].parent_idx = new_parent;
    nodes[leaf_idx].parent_idx = new_parent;

    refitUpward(new_parent);
    return leaf_idx;
}

void
RectTree::remove(uint32_t leaf_idx)
{
    assert(isLeaf(leaf_idx) && "RectTree::remove expects a valid leaf index");

    if (leaf_idx == root) {
        root = NULL_NODE;
        nodes[leaf_idx] = RectNode{};
        free_slots.push_back(leaf_idx);
        return;
    }

    const uint32_t parent = nodes[leaf_idx].parent_idx;
    const uint32_t grandparent = nodes[parent].parent_idx;
    const uint32_t sibling = (nodes[parent].child_a == leaf_idx)
                                 ? nodes[parent].child_b
                                 : nodes[parent].child_a;

    if (grandparent != NULL_NODE) {
        if (nodes[grandparent].child_a == parent) {
            nodes[grandparent].child_a = sibling;
        } else {
            nodes[grandparent].child_b = sibling;
        }
        nodes[sibling].parent_idx = grandparent;
    } else {
        root = sibling;
        nodes[sibling].parent_idx = NULL_NODE;
    }

    nodes[parent] = RectNode{};
    free_slots.push_back(parent);

    nodes[leaf_idx] = RectNode{};
    free_slots.push_back(leaf_idx);

    if (grandparent != NULL_NODE) {
        refitUpward(grandparent);
    }
}

bool
RectTree::update(uint32_t leaf_idx, RectShape new_rect)
{
    assert(isLeaf(leaf_idx) && "RectTree::update expects a valid leaf index");

    const RectShape current_rect = nodes[leaf_idx].rect;
    if (fat_margin > 0.0f) {
        if (contains(current_rect, new_rect))
            return false;
    } else if (exactMatch(current_rect, new_rect))
        return false;

    const uint32_t object_idx = nodes[leaf_idx].object_idx;
    remove(leaf_idx);
    const uint32_t reinserted_idx = insert(new_rect, object_idx);
    assert(reinserted_idx == leaf_idx);
    (void)reinserted_idx;
    return true;
}

void
RectTree::clear() noexcept
{
    nodes.clear();
    free_slots.clear();
    root = NULL_NODE;
}

uint32_t
RectTree::findBestSibling(RectShape leaf_rect) const
{
    const float leaf_perimeter = rectPerimeter(leaf_rect);

    uint32_t best_sibling = root;
    float best_cost = std::numeric_limits<float>::infinity();

    std::priority_queue<
        SiblingCandidate,
        std::vector<SiblingCandidate>,
        std::greater<SiblingCandidate>>
        candidates;
    candidates.push(SiblingCandidate{ .inherited_cost = 0.0f, .idx = root });

    while (!candidates.empty()) {
        const SiblingCandidate current = candidates.top();
        candidates.pop();

        if (leaf_perimeter + current.inherited_cost >= best_cost)
            break;

        const RectNode& node = nodes[current.idx];
        const RectShape combined = unionRect(leaf_rect, node.rect);
        const float direct_cost = rectPerimeter(combined);
        const float total_cost = direct_cost + current.inherited_cost;

        if (total_cost < best_cost) {
            best_cost = total_cost;
            best_sibling = current.idx;
        }

        if (!isLeaf(current.idx)) {
            const float delta_cost = direct_cost - rectPerimeter(node.rect);
            const float child_inherited = current.inherited_cost + delta_cost;

            if (leaf_perimeter + child_inherited < best_cost) {
                candidates.push(
                    SiblingCandidate{
                        .inherited_cost = child_inherited,
                        .idx = node.child_a,
                    }
                );
                candidates.push(
                    SiblingCandidate{
                        .inherited_cost = child_inherited,
                        .idx = node.child_b,
                    }
                );
            }
        }
    }

    return best_sibling;
}

void
RectTree::refitUpward(uint32_t idx) noexcept
{
    while (idx != NULL_NODE) {
        idx = balance(idx);
        assert(!isLeaf(idx));

        const uint32_t child_a = nodes[idx].child_a;
        const uint32_t child_b = nodes[idx].child_b;

        nodes[idx].height =
            1 + std::max(nodes[child_a].height, nodes[child_b].height);
        nodes[idx].rect = unionRect(nodes[child_a].rect, nodes[child_b].rect);

        idx = nodes[idx].parent_idx;
    }
}

uint32_t
RectTree::balance(uint32_t idx_a) noexcept
{
    if (isLeaf(idx_a) || nodes[idx_a].height < 2)
        return idx_a;

    const uint32_t idx_b = nodes[idx_a].child_a;
    const uint32_t idx_c = nodes[idx_a].child_b;
    const int32_t balance_factor = nodes[idx_c].height - nodes[idx_b].height;

    if (balance_factor > 1) {
        const uint32_t idx_f = nodes[idx_c].child_a;
        const uint32_t idx_g = nodes[idx_c].child_b;

        nodes[idx_c].child_a = idx_a;
        nodes[idx_c].parent_idx = nodes[idx_a].parent_idx;
        nodes[idx_a].parent_idx = idx_c;

        if (nodes[idx_c].parent_idx != NULL_NODE) {
            if (nodes[nodes[idx_c].parent_idx].child_a == idx_a)
                nodes[nodes[idx_c].parent_idx].child_a = idx_c;
            else
                nodes[nodes[idx_c].parent_idx].child_b = idx_c;
        } else
            root = idx_c;

        if (nodes[idx_f].height > nodes[idx_g].height) {
            nodes[idx_c].child_b = idx_f;
            nodes[idx_a].child_b = idx_g;
            nodes[idx_g].parent_idx = idx_a;
            nodes[idx_a].rect = unionRect(nodes[idx_b].rect, nodes[idx_g].rect);
            nodes[idx_c].rect = unionRect(nodes[idx_a].rect, nodes[idx_f].rect);
            nodes[idx_a].height =
                1 + std::max(nodes[idx_b].height, nodes[idx_g].height);
            nodes[idx_c].height =
                1 + std::max(nodes[idx_a].height, nodes[idx_f].height);
        } else {
            nodes[idx_c].child_b = idx_g;
            nodes[idx_a].child_b = idx_f;
            nodes[idx_f].parent_idx = idx_a;
            nodes[idx_a].rect = unionRect(nodes[idx_b].rect, nodes[idx_f].rect);
            nodes[idx_c].rect = unionRect(nodes[idx_a].rect, nodes[idx_g].rect);
            nodes[idx_a].height =
                1 + std::max(nodes[idx_b].height, nodes[idx_f].height);
            nodes[idx_c].height =
                1 + std::max(nodes[idx_a].height, nodes[idx_g].height);
        }

        return idx_c;
    }

    if (balance_factor < -1) {
        const uint32_t idx_d = nodes[idx_b].child_a;
        const uint32_t idx_e = nodes[idx_b].child_b;

        nodes[idx_b].child_a = idx_a;
        nodes[idx_b].parent_idx = nodes[idx_a].parent_idx;
        nodes[idx_a].parent_idx = idx_b;

        if (nodes[idx_b].parent_idx != NULL_NODE) {
            if (nodes[nodes[idx_b].parent_idx].child_a == idx_a)
                nodes[nodes[idx_b].parent_idx].child_a = idx_b;
            else
                nodes[nodes[idx_b].parent_idx].child_b = idx_b;
        } else
            root = idx_b;

        if (nodes[idx_d].height > nodes[idx_e].height) {
            nodes[idx_b].child_b = idx_d;
            nodes[idx_a].child_a = idx_e;
            nodes[idx_e].parent_idx = idx_a;
            nodes[idx_a].rect = unionRect(nodes[idx_c].rect, nodes[idx_e].rect);
            nodes[idx_b].rect = unionRect(nodes[idx_a].rect, nodes[idx_d].rect);
            nodes[idx_a].height =
                1 + std::max(nodes[idx_c].height, nodes[idx_e].height);
            nodes[idx_b].height =
                1 + std::max(nodes[idx_a].height, nodes[idx_d].height);
        } else {
            nodes[idx_b].child_b = idx_e;
            nodes[idx_a].child_a = idx_d;
            nodes[idx_d].parent_idx = idx_a;
            nodes[idx_a].rect = unionRect(nodes[idx_c].rect, nodes[idx_d].rect);
            nodes[idx_b].rect = unionRect(nodes[idx_a].rect, nodes[idx_e].rect);
            nodes[idx_a].height =
                1 + std::max(nodes[idx_c].height, nodes[idx_d].height);
            nodes[idx_b].height =
                1 + std::max(nodes[idx_a].height, nodes[idx_e].height);
        }

        return idx_b;
    }

    return idx_a;
}

} // namespace lili::detail
