#pragma once

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/common/slice_uv.hpp"

namespace lili {

/// @brief Central registry for defining and storing slice uvs.
class SliceRegistry : public AssetRegistry<Slice>
{
private:
    SliceRegistry() { add("core:none", Slice()); }
};

} // namespace lili
