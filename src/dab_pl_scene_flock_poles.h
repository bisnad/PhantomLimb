/** \file dab_pl_scene_flock_poles.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// 15 evolved poles that swim. They wait beside the stage where nobody sees them, until they are released. Then they cross
/// the whole stage from left to right, and leave it. "Scene4_Flock1" in the original software.
class FlockPolesScene : public Scene
{
public:
    std::string name() const override { return "flock of poles"; }
    bool usesOutlines() const override { return false; }

    int stateCount() const override { return 2; }
    std::string stateName(int pState) const override { return pState == 0 ? "waiting" : "released"; }
    float fadeTime(int pState) const override { return pState == 0 ? 0.0f : 2.0f; } ///< they turn to the stage before
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int poleCount() { return 15; }

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
