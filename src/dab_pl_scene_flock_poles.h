/** \file dab_pl_scene_flock_poles.h
*/

#pragma once

#include "dab_pl_scene_flock.h"

namespace dab
{

namespace pl
{

/// 15 evolved poles that cross the stage from left to right. "Scene4_Flock1" in the original software.
class FlockPolesScene : public FlockScene
{
public:
    std::string name() const override { return "flock of poles"; }
    FlockSettings settings() const override;
};

} // namespace pl

} // namespace dab
