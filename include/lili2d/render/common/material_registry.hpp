#pragma once

#include <string>

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/common/material.hpp"

namespace lili {

/// @brief Registry for managing materials globally.
class MaterialRegistry : public AssetRegistry<MaterialRegistry, Material>
{
    friend class AssetRegistry<MaterialRegistry, Material>;

private:
    MaterialRegistry() { add("core:none", Material()); }
};

} // namespace lili
