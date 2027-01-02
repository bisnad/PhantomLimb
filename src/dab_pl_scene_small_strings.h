/** \file dab_pl_scene_small_strings.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// 16 tiny strings in the front half. They begin as a point in the head of a person (skeleton 0), fill the outline of this
/// person (trackBoundary0), come out of it, are pushed aside, and finally swim away as creatures.
/// "Scene11_SmallStrings" in the original software.
class SmallStringsScene : public Scene
{
public:
    std::string type() const override { return "small strings"; }
    bool usesSkeletons() const override { return true; }
    void applyState(int pFromState, int pToState, float pMix) const override;

protected:
    std::vector<SceneSettings::SpecialKey> specialKeys() const override;
    void buildScene() override;
};

} // namespace pl

} // namespace dab
