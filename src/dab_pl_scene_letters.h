/** \file dab_pl_scene_letters.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Eight stars that are squeezed into small boxes in the back half, where they look like letters that move. One of them
/// appears first at the lower right, and moves to the others. "Scene10_Letters" in the original software.
class LettersScene : public Scene
{
public:
    std::string name() const override { return "letters"; }
    bool usesOutlines() const override { return false; }

    int stateCount() const override;
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;
    float segmentAlpha(const std::string& pSegmentName, int pState) const override;
    float widthScale(int pState) const override;

    static int letterCount() { return 8; }
    static std::string boxName(int pLetter) { return "boundary" + std::to_string(3 + pLetter); }

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
