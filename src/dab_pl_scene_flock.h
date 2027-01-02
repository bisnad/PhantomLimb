/** \file dab_pl_scene_flock.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Creatures that wait beside the stage where nobody sees them, until they are released. Then they cross the whole stage, and
/// leave it. They turn towards the stage at the release. Before, the scene measures
/// for a while in which direction each of them swims, because their shapes and velocities don't show it: they swing from side to side.
class FlockScene : public Scene
{
public:
    bool usesOutlines() const override { return false; }

    void applyState(int pFromState, int pToState, float pMix) const override;

protected:
    std::vector<SceneSettings::SpecialKey> specialKeys() const override;
    void buildScene() override;

private:
    struct Way
    {
        Vectorf<3> mCenter = Vectorf<3>::Zero(); ///< of the creature in the last step
        Vectorf<3> mSum = Vectorf<3>::Zero();
    };

    mutable std::vector<Way> mWays; ///< during the fade before the release
    mutable float mLastMix = 0.0f;
    int mSegmentCount = 0; ///< of each creature

    void measureWays(float pMix) const;
    void aim() const; ///< turns the creatures around their centers
};

} // namespace pl

} // namespace dab
