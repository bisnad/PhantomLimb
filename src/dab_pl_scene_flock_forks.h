/** \file dab_pl_scene_flock_forks.h
*/

#pragma once

#include "dab_pl_scene_flock.h"

namespace dab
{

namespace pl
{

/// 15 evolved forks that cross the stage from the lower right to the left. "Scene4_Flock2" in the original software.
class FlockForksScene : public FlockScene
{
public:
    std::string name() const override { return "flock of forks"; }
    FlockSettings settings() const override;
};

} // namespace pl

} // namespace dab
