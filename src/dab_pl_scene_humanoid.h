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
    std::string type() const override { return "humanoid"; }
    bool usesOutlines() const override { return false; }
    bool usesSkeletons() const override { return true; }
    void applyState(int pFromState, int pToState, float pMix) const override;

protected:
    std::vector<SceneSettings::SpecialKey> specialKeys() const override;

    float growTime() const; ///< seconds until the whole creature is grown
    void setLengths(float pGrowTime) const;

    void buildScene() override;
};

} // namespace pl

} // namespace dab
