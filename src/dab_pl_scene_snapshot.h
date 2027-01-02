/** \file dab_pl_scene_snapshot.h
*/

#pragma once

#include "dab_pl_serialize_data.h"
#include "dab_pl_vis_visualization_data.h"

#include <string>

namespace dab
{

namespace pl
{

/// Everything in the simulation at a certain moment, and its look. A state of a scene can consist of this.
///
/// It is saved in three files, so that creatures are separate from the settings of the simulation and from the look.
struct SceneSnapshot
{
    /// Names without the folder "configs".
    struct Files
    {
        std::string mCreatures;
        std::string mSimulation;
        std::string mVisualization;
    };

    SimulationData mSimulation;
    VisualizationData mVisualization;

    static SceneSnapshot gather(const RenderSettings& pSettings);

    /// The names of the files for a state: "creatures/scenes/<scene>/<state>.json" and so on.
    static Files files(const std::string& pScene, const std::string& pState);

    /// Throws a SerializeException if a file is missing or not valid.
    static SceneSnapshot load(const std::string& pConfigFolder, const Files& pFiles);

    /// Replaces the files if they exist, and adds missing folders. Throws a SerializeException if this isn't possible. If the
    /// simulation contains invalid numbers, nothing is written.
    void save(const std::string& pConfigFolder, const Files& pFiles) const;
};

} // namespace pl

} // namespace dab
