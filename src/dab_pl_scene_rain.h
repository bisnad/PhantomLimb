/** \file dab_pl_scene_rain.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Triangles that fall slowly through the whole stage, and come back at the top. They can bounce off persons in the front
/// half (trackBoundary0 and trackBoundary1). The values are in data/scenes/rain.json. "Scene5_Rain" in the original software.
class RainScene : public Scene
{
public:
    std::string type() const override { return "rain"; }

protected:
    void buildScene() override;
};

} // namespace pl

} // namespace dab
