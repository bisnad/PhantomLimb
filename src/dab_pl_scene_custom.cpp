/** \file dab_pl_scene_custom.cpp
*/

#include "dab_pl_scene_custom.h"
#include "dab_pl_scene_snapshot.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

bool
CustomScene::usesOutlines() const
{
    const std::vector<Boundary>& boundaries = mSettings.states()[0].mSnapshot->mSimulation.mBoundaries;
    return std::any_of(boundaries.begin(), boundaries.end(), [](const Boundary& pBoundary) { return pBoundary.name() == trackBoundaryName(0); });
}

bool
CustomScene::usesSkeletons() const
{
    return !mSettings.states()[0].mSnapshot->mSimulation.mSkeletonAttachments.empty();
}
