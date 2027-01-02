/** \file dab_pl_scene_file.h
*/

#pragma once

#include "dab_pl_scene_settings.h"
#include "dab_pl_scene_snapshot.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Writes the settings files of scenes. All functions return a text, so that nothing is lost if something goes wrong.
class SceneFile
{
public:
    /// The name of a file or folder for a scene or state: "My Scene" becomes "My_Scene". Throws a SerializeException if the
    /// name contains something that isn't possible in the names of files.
    static std::string fileName(const std::string& pName);

    /// A state that consists of a snapshot.
    struct State
    {
        std::string mName;
        float mFadeTime = 0.0f;
        SceneSnapshot::Files mFiles;
        std::vector<std::string> mCreatureSources; ///< not in the file if it is empty
    };

    /// A new file for a CustomScene. pView: nullptr if it shows the stage.
    static std::string write(const std::string& pName, const SceneSettings::View* pView, const State& pState);

    /// Adds a state at the end, or replaces an existing one. The rest of the text stays as it is, because files can be written
    /// by hand. pIndex: of the state to replace, or negative. Throws a SerializeException if the text contains no states.
    static std::string setState(const std::string& pText, const State& pState, int pIndex);
};

} // namespace pl

} // namespace dab
