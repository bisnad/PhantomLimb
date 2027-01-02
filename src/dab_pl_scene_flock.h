/** \file dab_pl_scene_flock.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// What is different between the flocks. Angles are in radians, and y points downwards.
struct FlockSettings
{
    std::string mFile; ///< of the creature, in the folder of the scenes
    int mSegmentCount; ///< of each creature
    int mSpringStepCount;
    float mSpringStepSize;
    float mDamping;
    float mPropulsion;
    float mViscosity;
    Vectorf<2> mWaitingMin; ///< the area beside the stage
    Vectorf<2> mWaitingMax;
    Vectorf<3> mDirection; ///< of the creatures in the beginning
    Vectorf<3> mTarget; ///< at the other end of the stage
    float mStartAngle; ///< added to the direction of the target, because the creatures don't swim straight
};

/// Creatures that wait beside the stage where nobody sees them, until they are released. Then they cross the whole stage, and
/// leave it. They turn towards the stage at the release. Before, the scene measures
/// for a while in which direction each of them swims, because their shapes and velocities don't show it: they swing from side to side.
class FlockScene : public Scene
{
public:
    bool usesOutlines() const override { return false; }

    int stateCount() const override { return 2; }
    std::string stateName(int pState) const override { return pState == 0 ? "waiting" : "released"; }
    float fadeTime(int pState) const override { return pState == 0 ? 0.0f : 3.0f; } ///< the time to measure the directions
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int creatureCount() { return 15; }
    virtual FlockSettings settings() const = 0;

protected:
    void buildScene(const std::string& pDataFolder) const override;

private:
    struct Way
    {
        Vectorf<3> mCenter = Vectorf<3>::Zero(); ///< of the creature in the last step
        Vectorf<3> mSum = Vectorf<3>::Zero();
    };

    mutable std::vector<Way> mWays; ///< during the fade before the release
    mutable float mLastMix = 0.0f;

    void measureWays(float pMix) const;
    void aim() const; ///< turns the creatures around their centers
};

} // namespace pl

} // namespace dab
