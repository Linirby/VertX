#pragma once

#include "lili2d/geometry/rect_shape.hpp"
#include <cstdint>
#include <vector>

namespace lili::detail {

struct NodeRect
{
    RectShape rect{};
    uint32_t object_idx = 0;
    uint32_t parent_idx = 0;
    uint32_t child_a = 0;
    uint32_t child_b = 0;
    bool is_leaf = false;
};

class TreeRect
{
public:
    TreeRect() {}

private:
    std::vector<NodeRect> nodes{};
    uint32_t root_idx = 0;
};

} // namespace lili::detail
