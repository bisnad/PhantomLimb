/** \file dab_pl_scene_pole_dance.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Eight poles between the joints of a dancer (skeleton 0). Each pole begins as a straight line from one joint to another,
/// and continues from there as a flexible string. In the first state, the strings only follow the dancer. In the other ones,
/// they take over the movements of evolved poles. Without a dancer, the poles are next to the stage.
/// "Scene16_PoleDance" in the original software.
class PoleDanceScene : public Scene
{
public:
    std::string type() const override { return "pole dance"; }
    bool usesOutlines() const override { return false; }
    bool usesSkeletons() const override { return true; }

    /// The settings of the states are called "settings0" to "settings4", and can also be applied to single poles.
    void applyState(int pFromState, int pToState, float pMix) const override;

    std::string startJoint(int pPoleIndex) const { return mSettings.texts("StartJoints")[pPoleIndex]; }
    std::string endJoint(int pPoleIndex) const { return mSettings.texts("EndJoints")[pPoleIndex]; }

protected:
    std::vector<SceneSettings::SpecialKey> specialKeys() const override;
    void buildScene() override;
};

} // namespace pl

} // namespace dab
