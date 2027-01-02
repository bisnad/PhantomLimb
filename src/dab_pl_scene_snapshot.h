/** \file dab_pl_scene_snapshot.h
*/

#pragma once

#include "dab_pl_serialize_data.h"
#include "dab_pl_vis_visualization_data.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Everything in the simulation at a certain moment, and its look. A state of a scene can consist of this.
///
/// It is saved in three files, so that creatures are separate from the settings of the simulation and from the look. The last
/// two can also be files that several scenes share. Values that are missing in them, such as the light in files of the original
/// software, are always the same: the default light, three dimensions, and the default look of the file for other segments.
struct SceneSnapshot
{
    /// Names without the folder "configs".
    struct Files
    {
        std::string mCreatures;
        std::string mSimulation;
        std::string mVisualization;
    };

    Files mFiles; ///< empty if it was not loaded
    std::vector<std::string> mCreatureSources; ///< files from which the creatures came originally. Only an information

    SimulationData mSimulation;
    VisualizationData mVisualization;

    static SceneSnapshot gather(const RenderSettings& pSettings);

    /// The names of the files for a state: "creatures/scenes/<scene>/<state>.json" and so on.
    static Files files(const std::string& pScene, const std::string& pState);

    /// Throws a SerializeException if a file is missing or not valid.
    static SceneSnapshot load(const std::string& pConfigFolder, const Files& pFiles);

    /// Replaces the files if they exist, and adds missing folders. Throws a SerializeException if this isn't possible. If the
    /// simulation contains invalid numbers, nothing is written.
    ///
    /// pShared: other files for the simulation and the look, which can be empty. The first one that has the same content as this
    /// snapshot is used instead of a new file. They are never changed. Files of other scenes are not used, because they are
    /// deleted or replaced together with their scene. Returns the files that belong to the snapshot now.
    Files save(const std::string& pConfigFolder, const Files& pFiles, const std::vector<Files>& pShared = {}) const;
};

} // namespace pl

} // namespace dab
