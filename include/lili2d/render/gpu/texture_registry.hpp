#pragma once

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/gpu/texture.hpp"

namespace lili {

class TextureRegistry : public AssetRegistry<Texture>
{
    // [TODO] add a default texture
    // private:
    //     TextureRegistry() { add("core:default", ); }
};

} // namespace lili
