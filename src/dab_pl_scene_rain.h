/** \file dab_pl_scene_rain.h
*/

#pragma once

#include "dab_pl_scene.h"
#include "dab_pl_scene_settings.h"

namespace dab
{

namespace pl
{

/// Triangles that fall slowly through the whole stage, and come back at the top. They can bounce off persons in the front
/// half (trackBoundary0 and trackBoundary1). The values are in data/scenes/rain.json. "Scene5_Rain" in the original software.
class RainScene : public Scene
{
public:
    std::string name() const override { return "rain"; }

    int stateCount() const override { return static_cast<int>(mSettings.states().size()); } ///< 0 before build()
    std::string stateName(int pState) const override { return mSettings.states()[pState].mName; }
    float fadeTime(int pState) const override { return mSettings.states()[pState].mFadeTime; }
    void applyState(int pFromState, int pToState, float pMix) const override { mSettings.applyState(pFromState, pToState, pMix); }

protected:
    void buildScene(const std::string& pDataFolder) override;

    SceneSettings mSettings;
};

} // namespace pl

} // namespace dab
