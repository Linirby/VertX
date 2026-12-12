#pragma once

#include "lili2d/core/asset_registry.hpp"
#include "lili2d/render/common/animation.hpp"

namespace lili {

/// @brief Registry for managing animations globally.
class AnimationRegistry : public AssetRegistry<Animation>
{
private:
    AnimationRegistry() { add("core:none", Animation()); }
};

} // namespace lili
