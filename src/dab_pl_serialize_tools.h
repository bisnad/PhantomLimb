/** \file dab_pl_serialize_tools.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_serialize_data.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_vis_visualization_data.h"

#include <string>

namespace dab
{

namespace pl
{

class BodySegment;

/// Saves and restores simulations, creatures, and the look of creatures. Uses the same JSON files as the
/// original software.
///
/// All functions throw a SerializeException if something goes wrong. In this case, the restore functions
/// leave everything as it was.
///
/// File names are used as they are, so an app has to pass them through ofToDataPath().
class SerializeTools : public Singleton<SerializeTools>
{
public:
    friend class SnapshotFade;

    /// Everything in the simulation: settings, boundaries, skeletons, and all creatures with their current state.
    /// Not included: the solver, and springs that don't belong to a body segment.
    void saveSimulation(const std::string& pFileName);

    /// Adds the creatures and boundaries of a file to the simulation, and replaces the settings. Boundaries
    /// with the same name are replaced. Skeletons are added if there are not enough. Fails if a segment or neuron of the file exists already, so you
    /// usually have to remove the existing creatures first.
    void restoreSimulation(const std::string& pFileName);

    /// A creature, including all neurons it is connected to. pSegmentName can be any of its segments, or a
    /// regular expression. In this case, the creature with the first matching segment is saved.
    void saveCreature(const std::string& pSegmentName, const std::string& pFileName);

    /// Adds a creature without changing its position, direction and names.
    void restoreCreature(const std::string& pFileName);

    /// Adds a creature. All names start with pCreatureName and "_", unless it is empty. The center of the
    /// creature is placed at pPosition, and the creature is turned towards pDirection.
    ///
    /// The scale applies to the positions and springs. Like in the original software, it has no effect on
    /// length motors, which pull their springs back to the original length.
    void restoreCreature(const std::string& pFileName, const std::string& pCreatureName, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale);

    /// The look of all segments and wings in the BodyVisualization, and the settings of the renderers.
    void saveVisualization(const std::string& pFileName, const RenderSettings& pSettings);

    /// Changes the default styles, and the styles of all segments that are mentioned in the file. Creates
    /// missing wings. Segments in the file that don't exist are ignored. Call this after the creatures
    /// were created.
    RenderSettings restoreVisualization(const std::string& pFileName);

    // the same as text

    std::string serializeSimulation() const;
    void deserializeSimulation(const std::string& pText);
    std::string serializeCreature(const std::string& pSegmentName) const;
    CreatureData gatherCreature(const std::string& pSegmentName) const; ///< not as text
    void deserializeCreature(const std::string& pText);
    void deserializeCreature(const std::string& pText, const std::string& pCreatureName, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale);
    std::string serializeVisualization(const RenderSettings& pSettings) const;
    RenderSettings deserializeVisualization(const std::string& pText);

    // the same as data

    SimulationData gatherSimulation() const;
    void restoreSimulation(const SimulationData& pData);
    VisualizationData gatherVisualization(const RenderSettings& pSettings) const;
    static VisualizationData readVisualization(const std::string& pText);
    static std::string write(const VisualizationData& pData);
    RenderSettings applyVisualization(const VisualizationData& pData);

    // text files

    static std::string load(const std::string& pFileName);
    static void save(const std::string& pText, const std::string& pFileName);

protected:

    static CreatureData gather(const std::vector<const BodySegment*>& pSegments, bool pAllNeurons);

    static void addPrefix(CreatureData& pCreature, const std::string& pPrefix);
    static void transform(CreatureData& pCreature, const Vectorf<3>& pPosition, const Vectorf<3>& pDirection, float pScale);

    /// Makes sure that create() can't fail.
    static void check(const CreatureData& pCreatures);
    /// If pReplaceSkeletonNeurons is false, existing neurons of skeletons stay as they are.
    static void create(const CreatureData& pCreatures, bool pReplaceSkeletonNeurons);

    static void applySegmentDefaults(const SegmentData& pDefaults);
    static void gatherSkeletons(SimulationData& pData);
    static void createAttachments(const std::vector<SkeletonAttachmentData>& pAttachments);
};

} // namespace pl

} // namespace dab
