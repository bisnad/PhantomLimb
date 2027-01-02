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

    int stateCount() const override;
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;
    float widthScale(int pState) const override;

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
