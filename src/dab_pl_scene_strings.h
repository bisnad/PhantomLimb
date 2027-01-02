/** \file dab_pl_scene_strings.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Vertical strings that are fixed at both ends, 12 in each half of the stage. They react to tracked persons.
///
/// At the beginning, they are straight. Then they float, lift up, move like an amoeba inside of the persons, and finally
/// fall down.
///
/// "Scene1_Wall" and "Scene8_Strings" in the original software, which are the same.
class StringsScene : public Scene
{
public:
    std::string name() const override { return "strings"; }

    int stateCount() const override { return 5; }
    std::string stateName(int pState) const override;
    float fadeTime(int pState) const override;
    void applyState(int pFromState, int pToState, float pMix) const override;

    static int stringCount() { return 12; } ///< in each half

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
