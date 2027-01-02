/** \file dab_pl_scene_strings.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// Vertical strings that are fixed at both ends, 12 in each half of the stage. Tracked persons push them aside.
/// "Scene1_Wall" and "Scene8_Strings" in the original software, which are the same.
class StringsScene : public Scene
{
public:
    std::string name() const override { return "strings"; }

    static int stringCount() { return 12; } ///< in each half

protected:
    void buildScene(const std::string& pDataFolder) const override;
};

} // namespace pl

} // namespace dab
