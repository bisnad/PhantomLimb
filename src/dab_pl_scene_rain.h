/** \file dab_pl_scene_rain.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// 40 triangles that fall slowly through the whole stage, and come back at the top. They can bounce off persons in the
/// front half (trackBoundary0 and trackBoundary1). "Scene5_Rain" in the original software.
class RainScene : public Scene
{
public:
    std::string name() const override { return "rain"; }

    int stateCount() const override { return 3; }
    std::string stateName(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int dropCount() { return 40; }

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
