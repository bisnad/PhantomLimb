/** \file dab_pl_scene_flock_forks.cpp
*/

#include "dab_pl_scene_flock_forks.h"

using namespace dab;
using namespace dab::pl;

FlockSettings
FlockForksScene::settings() const
{
    FlockSettings settings;
    settings.mFile = "forks/Generation44_Phenotype5.json";
    settings.mSegmentCount = 5;
    settings.mSpringStepCount = 10;
    settings.mSpringStepSize = 0.07f;
    settings.mDamping = 0.0444f;
    settings.mPropulsion = 0.3863f;
    settings.mViscosity = 0.0f;
    settings.mWaitingMin = Vectorf<2>(2.5f, 1.0f); // more to the right than in the original, so that nobody sees them
    settings.mWaitingMax = Vectorf<2>(3.1f, 2.1f);
    settings.mDirection = Vectorf<3>(-0.5f, -1.0f, 0.0f);
    settings.mTarget = Vectorf<3>(0.0f, 0.25f * height(), 0.0f);
    settings.mStartAngle = 0.3f; // they turn to the left by about 2 degrees per second

    return settings;
}
