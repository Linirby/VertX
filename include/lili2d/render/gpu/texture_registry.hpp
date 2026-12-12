#pragma once

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/gpu/texture.hpp"

namespace lili {

class TextureRegistry : public AssetRegistry<TextureRegistry, Texture>
{
    friend class AssetRegistry<TextureRegistry, Texture>;

private:
    // [TODO] add a default texture
    TextureRegistry() {}
};

} // namespace lili
