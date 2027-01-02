/** \file dab_pl_scene_flock_poles.cpp
*/

#include "dab_pl_scene_flock_poles.h"

using namespace dab;
using namespace dab::pl;

FlockSettings
FlockPolesScene::settings() const
{
    FlockSettings settings;
    settings.mFile = "poles/Generation64_Phenotype16.json";
    settings.mSegmentCount = 3;
    settings.mSpringStepCount = 20;
    settings.mSpringStepSize = 0.0862f;
    settings.mDamping = 0.0065f;
    settings.mPropulsion = 0.0798f;
    settings.mViscosity = 0.1121f;
    settings.mWaitingMin = Vectorf<2>(-1.1f, 0.0f); // more to the left than in the original, so that nobody sees the tails
    settings.mWaitingMax = Vectorf<2>(-0.5f, height());
    settings.mDirection = Vectorf<3>::UnitX();
    settings.mTarget = Vectorf<3>(width(), 0.5f * height(), 0.0f);
    settings.mStartAngle = 0.4f; // they turn to the left by 3 to 4 degrees per second

    return settings;
}
