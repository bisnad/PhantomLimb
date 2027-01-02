/** \file dab_pl_snapshot_fade.h
*/

#pragma once

#include "dab_pl_scene_snapshot.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Changes the simulation and its look gradually, from the current situation to a snapshot. Creatures continue to move.
///
/// - Numbers change gradually. As in the scenes, something is switched on at the end, and switched off at the beginning.
/// - Free mass points keep their positions. Fixed ones (mass 0) move to the positions in the snapshot.
/// - If the snapshot contains other creatures, or if their bodies or networks differ, creatures are created again at the
///   beginning. The parts that exist already keep their positions. New parts are added to them, and become visible gradually.
/// - The outlines of tracked persons and the positions of skeletons don't change.
class SnapshotFade
{
public:
    /// Begins at once: removes what is not in the snapshot, and adds what is missing.
    SnapshotFade(const RenderSettings& pSettings, const SceneSnapshot& pTarget);

    /// Call this with increasing values until 1 is reached. Returns settings for the renderers.
    RenderSettings update(float pMix);

protected:
    /// A mass point that doesn't react to forces.
    struct FixedPoint
    {
        std::string mSegment;
        unsigned int mIndex;
        Vectorf<3> mStart;
        Vectorf<3> mEnd;
    };

    void rebuildCreatures();
    void prepareSimulation();
    void prepareAttachments();
    void preparePoints();
    void prepareLook();

    void updateSimulation(float pMix) const;
    void updateBoundaries(float pMix) const;
    void updateCreatures(float pMix) const;
    RenderSettings updateLook(float pMix) const;

    SceneSnapshot mFrom;
    SceneSnapshot mTo;
    std::vector<FixedPoint> mFixedPoints;
};

} // namespace pl

} // namespace dab
