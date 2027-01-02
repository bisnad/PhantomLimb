/** \file dab_pl_scene_hand.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A creature with six fingers. At the beginning, it swims freely in the front half. Then it slows down and attaches itself to
/// the left hand of a dancer (skeleton 0), where it becomes a stiff hand, and finally a soft one.
/// "Scene3_Hand" and "Scene21_TwoHand" in the original software, which are the same.
class HandScene : public Scene
{
public:
    std::string name() const override { return "hand"; }
    bool usesOutlines() const override { return false; }
    bool usesSkeletons() const override { return true; }
    float segmentAlpha(const std::string& pSegmentName, int pState) const override { return pSegmentName == segmentName(0, 0) ? 0.0f : 1.0f; }

    int stateCount() const override { return 4; }
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int fingerCount() { return 6; } ///< segments 1 to 6

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
