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
    std::string type() const override { return "letters"; }
    bool usesOutlines() const override { return false; }

    static std::string boxName(int pLetter) { return "boundary" + std::to_string(3 + pLetter); }

protected:
    Vectorf<3> creaturePosition(int pCreatureIndex) const override;
    void buildScene() override;
};

} // namespace pl

} // namespace dab
