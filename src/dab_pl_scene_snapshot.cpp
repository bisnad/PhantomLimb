/** \file dab_pl_scene_snapshot.cpp
*/

#include "dab_pl_scene_snapshot.h"
#include "dab_pl_serialize_tools.h"

#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

using namespace dab;
using namespace dab::pl;

namespace
{

/// Adds the folders of a file. Nothing happens if they exist. Problems are noticed when the file is written.
void
createFolders(const std::string& pConfigFolder, const std::string& pFileName)
{
    for (size_t end = pFileName.find('/'); end != std::string::npos; end = pFileName.find('/', end + 1))
    {
        const std::string folder = pConfigFolder + "/" + pFileName.substr(0, end);
#ifdef _WIN32
        _mkdir(folder.c_str());
#else
        mkdir(folder.c_str(), 0755);
#endif
    }
}

} // namespace

SceneSnapshot
SceneSnapshot::gather(const RenderSettings& pSettings)
{
    SceneSnapshot snapshot;
    snapshot.mSimulation = SerializeTools::get().gatherSimulation();
    snapshot.mVisualization = SerializeTools::get().gatherVisualization(pSettings);
    return snapshot;
}

SceneSnapshot::Files
SceneSnapshot::files(const std::string& pScene, const std::string& pState)
{
    const std::string name = "/scenes/" + pScene + "/" + pState + ".json";
    Files files;
    files.mCreatures = "creatures" + name;
    files.mSimulation = "simulations" + name;
    files.mVisualization = "visualizations" + name;
    return files;
}

SceneSnapshot
SceneSnapshot::load(const std::string& pConfigFolder, const Files& pFiles)
{
    const std::string creatures = SerializeTools::load(pConfigFolder + "/" + pFiles.mCreatures);
    const std::string simulation = SerializeTools::load(pConfigFolder + "/" + pFiles.mSimulation);
    const std::string visualization = SerializeTools::load(pConfigFolder + "/" + pFiles.mVisualization);

    SceneSnapshot snapshot;
    try
    {
        SerializeFormat::readCreature(creatures);
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(pFiles.mCreatures + ": " + exception.what());
    }
    try
    {
        snapshot.mSimulation = SerializeFormat::readSimulation(simulation, creatures);
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(pFiles.mSimulation + ": " + exception.what());
    }
    try
    {
        snapshot.mVisualization = SerializeTools::readVisualization(visualization);
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(pFiles.mVisualization + ": " + exception.what());
    }

    return snapshot;
}

void
SceneSnapshot::save(const std::string& pConfigFolder, const Files& pFiles) const
{
    SimulationData simulation = mSimulation;
    simulation.mCreatures = CreatureData();

    // this fails if there is a problem, so it comes first
    const std::string creatureText = SerializeFormat::write(mSimulation.mCreatures);
    const std::string simulationText = SerializeFormat::write(simulation);
    const std::string visualizationText = SerializeTools::write(mVisualization);

    for (const std::string& file : { pFiles.mCreatures, pFiles.mSimulation, pFiles.mVisualization }) createFolders(pConfigFolder, file);
    SerializeTools::save(creatureText, pConfigFolder + "/" + pFiles.mCreatures);
    SerializeTools::save(simulationText, pConfigFolder + "/" + pFiles.mSimulation);
    SerializeTools::save(visualizationText, pConfigFolder + "/" + pFiles.mVisualization);
}
