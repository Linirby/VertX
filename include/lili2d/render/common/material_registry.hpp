#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/common/material.hpp"

namespace lili {

/// @brief Registry for managing materials globally.
class MaterialRegistry : public AssetRegistry<Material>
{
private:
    MaterialRegistry() { add("core:none", Material()); }
};

} // namespace lili
