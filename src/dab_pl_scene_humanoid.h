/** \file dab_pl_scene_humanoid.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A creature with the shape of a human: a spine, two arms and two legs. It grows from a small point, takes over the posture of
/// a dancer (skeleton 0), and then moves on its own. "Scene19_Humanoid" in the original software.
class HumanoidScene : public Scene
{
public:
    std::string name() const override { return "humanoid"; }
    bool usesOutlines() const override { return false; }
    bool usesSkeletons() const override { return true; }

    int stateCount() const override;
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int attachmentCount(); ///< points of the creature that follow a joint
    static std::string attachmentName(int pIndex);

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
