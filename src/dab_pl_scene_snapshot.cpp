/** \file dab_pl_scene_snapshot.cpp
*/

#include "dab_pl_scene_snapshot.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>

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

/// Adds the values that are missing in the files of the original software, and in files that were saved with other creatures.
void
addMissingValues(SimulationData& pSimulation, VisualizationData& pVisualization, const CreatureData& pCreatures, const std::vector<Boundary>& pBoundaries)
{
    if (pSimulation.mSpace == SimulationData::Space::Unknown) pSimulation.mSpace = SimulationData::Space::Spatial;
    if (!pVisualization.mLightKnown) pVisualization.mSettings.mLight = LightSettings();
    pVisualization.mLightKnown = true;

    for (const SegmentData& segment : pCreatures.mSegments)
    {
        auto& styles = pVisualization.mSegments;
        const bool exists = std::any_of(styles.begin(), styles.end(), [&](const std::pair<std::string, VisualStyle>& pStyle) { return pStyle.first == segment.mName; });
        if (!exists) styles.push_back({ segment.mName, pVisualization.mDefaultSegmentStyle });
    }
    for (const Boundary& boundary : pBoundaries)
    {
        auto& regions = pVisualization.mRegions;
        if (std::any_of(regions.begin(), regions.end(), [&](const RegionData& pRegion) { return pRegion.mBoundary == boundary.name(); })) continue;
        RegionData region;
        region.mBoundary = boundary.name();
        region.mColor = BodyVisualization::get().defaultRegionColor();
        regions.push_back(region);
    }
}

/// Every scene adds skeletons for tracked persons. They make no difference as long as they are not visible and have the
/// original sensors.
void
removeUnusedSkeletons(SimulationData& pSimulation)
{
    const SkeletonFormat& standard = *SkeletonFormat::standard();
    std::vector<ActuatorData>& sensors = pSimulation.mSkeletonSensors;
    for (size_t sI = pSimulation.mSkeletons.size(); sI-- > 0;)
    {
        const SkeletonTrackData& skeleton = pSimulation.mSkeletons[sI];
        if (skeleton.mValid || *skeleton.mFormat != standard) continue;

        const std::string prefix = "Skeleton" + std::to_string(skeleton.mSkeletonId) + "_";
        const auto isUnchanged = [&](const ActuatorData& pSensor)
        {
            return std::any_of(standard.bones().begin(), standard.bones().end(), [&](const SkeletonFormat::Bone& pBone)
            {
                return pSensor.mName == prefix + pBone.mName + "DirSensor" && pSensor.mEffectScale == 1.0f
                    && pSensor.mMinDirection == pBone.mMinDirection && pSensor.mMaxDirection == pBone.mMaxDirection;
            });
        };
        const auto belongs = [&](const ActuatorData& pSensor) { return pSensor.mName.compare(0, prefix.size(), prefix) == 0; };
        if (!std::all_of(sensors.begin(), sensors.end(), [&](const ActuatorData& pSensor) { return !belongs(pSensor) || isUnchanged(pSensor); })) continue;

        sensors.erase(std::remove_if(sensors.begin(), sensors.end(), belongs), sensors.end());
        pSimulation.mSkeletons.erase(pSimulation.mSkeletons.begin() + sI);
    }
}

std::string
settingsText(SimulationData pSimulation)
{
    pSimulation.mCreatures = CreatureData();
    removeUnusedSkeletons(pSimulation);
    return SerializeFormat::write(pSimulation);
}

/// Only what has an effect on these creatures and boundaries, and in the same order.
std::string
lookText(VisualizationData pLook, const CreatureData& pCreatures, const std::vector<Boundary>& pBoundaries)
{
    pLook.mSettings.mViewScale = RenderSettings().mViewScale; // only used by the original software
    pLook.mSettings.mViewTranslation = RenderSettings().mViewTranslation;

    const auto segments = pLook.mSegments;
    pLook.mSegments.clear();
    for (const SegmentData& segment : pCreatures.mSegments)
    {
        for (const auto& style : segments) if (style.first == segment.mName) pLook.mSegments.push_back(style);
    }

    const auto wings = pLook.mWings;
    pLook.mWings.clear();
    for (const auto& wing : wings)
    {
        const bool exists = std::all_of(wing.first.begin(), wing.first.end(), [&](const std::string& pName)
        {
            return std::any_of(pCreatures.mSegments.begin(), pCreatures.mSegments.end(), [&](const SegmentData& pSegment) { return pSegment.mName == pName; });
        });
        if (exists) pLook.mWings.push_back(wing);
    }

    const auto regions = pLook.mRegions;
    pLook.mRegions.clear();
    for (const Boundary& boundary : pBoundaries)
    {
        for (const RegionData& region : regions) if (region.mBoundary == boundary.name()) pLook.mRegions.push_back(region);
    }

    return SerializeTools::write(pLook);
}

/// Not a file that belongs to a scene, and inside of the folder "configs".
bool
canBeShared(const std::string& pFileName)
{
    return !pFileName.empty() && pFileName.find("/scenes/") == std::string::npos && pFileName.find("..") == std::string::npos;
}

} // namespace

SceneSnapshot
SceneSnapshot::gather
(const RenderSettings& pSettings)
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
    snapshot.mFiles = pFiles;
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

    addMissingValues(snapshot.mSimulation, snapshot.mVisualization, snapshot.mSimulation.mCreatures, snapshot.mSimulation.mBoundaries);
    return snapshot;
}

SceneSnapshot::Files
SceneSnapshot::save(const std::string& pConfigFolder, const Files& pFiles, const std::vector<Files>& pShared) const
{
    SimulationData simulation = mSimulation;
    simulation.mCreatures = CreatureData();

    // this fails if there is a problem, so it comes first
    const std::string creatureText = SerializeFormat::write(mSimulation.mCreatures);
    const std::string simulationText = SerializeFormat::write(simulation);
    const std::string visualizationText = SerializeTools::write(mVisualization);

    const CreatureData& creatures = mSimulation.mCreatures;
    const std::vector<Boundary>& boundaries = mSimulation.mBoundaries;
    Files result = pFiles;
    bool simulationShared = false, lookShared = false;
    for (const Files& shared : pShared)
    {
        // files that are missing, damaged or don't fit to the creatures are not used
        if (!simulationShared && canBeShared(shared.mSimulation))
        {
            try
            {
                SimulationData file = SerializeFormat::readSimulation(SerializeTools::load(pConfigFolder + "/" + shared.mSimulation), creatureText);
                VisualizationData unused;
                addMissingValues(file, unused, creatures, boundaries);
                simulationShared = file.mDampingKnown && settingsText(file) == settingsText(mSimulation);
                if (simulationShared) result.mSimulation = shared.mSimulation;
            }
            catch (const SerializeException&) {}
        }
        if (!lookShared && canBeShared(shared.mVisualization))
        {
            try
            {
                VisualizationData file = SerializeTools::readVisualization(SerializeTools::load(pConfigFolder + "/" + shared.mVisualization));
                SimulationData unused;
                addMissingValues(unused, file, creatures, boundaries);
                lookShared = lookText(file, creatures, boundaries) == lookText(mVisualization, creatures, boundaries);
                if (lookShared) result.mVisualization = shared.mVisualization;
            }
            catch (const SerializeException&) {}
        }
    }

    createFolders(pConfigFolder, pFiles.mCreatures);
    SerializeTools::save(creatureText, pConfigFolder + "/" + pFiles.mCreatures);
    if (!simulationShared)
    {
        createFolders(pConfigFolder, pFiles.mSimulation);
        SerializeTools::save(simulationText, pConfigFolder + "/" + pFiles.mSimulation);
    }
    if (!lookShared)
    {
        createFolders(pConfigFolder, pFiles.mVisualization);
        SerializeTools::save(visualizationText, pConfigFolder + "/" + pFiles.mVisualization);
    }
    return result;
}
