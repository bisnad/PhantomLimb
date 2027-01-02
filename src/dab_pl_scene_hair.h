/** \file dab_pl_scene_hair.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Hair that grows upwards like grass from the floor of the front half. Gravity pulls it up. Tracked persons push it aside.
/// "Scene13_Hair" in the original software.
class HairScene : public Scene
{
public:
    std::string name() const override { return "hair"; }

    static int hairCount() { return 15; }

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
