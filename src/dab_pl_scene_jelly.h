/** \file dab_pl_scene_jelly.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A jellyfish with a spine and 24 tentacles, which beat one after the other. The height of the left hand of a dancer
/// (skeleton 0) bends the spine. It breaks into small jellyfish, and then all tentacles gather at a foot, a hand and the head.
/// "Scene9_Jelly" in the original software.
class JellyScene : public Scene
{
public:
    std::string name() const override { return "jelly"; }
    bool usesOutlines() const override { return false; }
    bool usesSkeletons() const override { return true; }

    int stateCount() const override;
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int tentacleCount() { return 24; }
    static std::string tentacleName(int pIndex); ///< from 0
    static int spinePartCount() { return 7; } ///< after it broke
    static std::string spineName(int pPart = 0);

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
