/** \file dab_pl_scene_monster.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A large creature with many arms in the whole stage, whose lines become thicker and thicker.
/// "Scene24_Monster" in the original software.
class MonsterScene : public Scene
{
public:
    std::string name() const override { return "monster"; }
    bool usesOutlines() const override { return false; }

protected:
    void buildScene() override;
};

} // namespace pl

} // namespace dab
