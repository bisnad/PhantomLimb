/** \file dab_pl_scene_walker.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A creature with six legs and two antennae that walks in a box with friction. It is not a scene of the original software, and
/// has a camera of its own instead of the stage. WalkerBuilder creates its body and its gait.
class WalkerScene : public Scene
{
public:
    std::string type() const override { return "walker"; }
    bool usesOutlines() const override { return false; }

protected:
    void buildScene() override;
};

} // namespace pl

} // namespace dab
