/** \file dab_pl_scene.h
*/

#pragma once

#include "dab_pl_scene_settings.h"
#include "dab_pl_sim_boundary.h"

#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class BodySegment;

/// A simulation for the stage, which was a separate program in the original software.
///
/// All scenes use the same stage: a front half with x from 0 to 1, and a back half from 1 to 2. Both are 1.6 high.
/// As in an image, y = 0 is at the top, and y points downwards.
/// They also share these objects:
///
/// - four skeletons for tracked persons
/// - the boundaries "trackBoundary0" to "trackBoundary9" for the outlines of tracked persons. 0 to 4 belong to the front,
///   5 to 9 to the back. They are empty and switched off until a tracker sets them.
/// - "boundary0" around the whole stage, "boundary1" around the front half, "boundary2" around the back half
///
/// The names of creatures start with "creature0_", "creature1_" and so on.
class Scene
{
public:
    virtual ~Scene() = default;

    virtual std::string name() const = 0;

    virtual bool usesOutlines() const { return true; } ///< creatures react to the outlines of persons
    virtual bool usesSkeletons() const { return false; } ///< creatures are attached to persons

    /// How visible a body segment is, between 0 (not drawn) and 1.
    float segmentAlpha(const std::string& pSegmentName, int pState) const;

    /// How wide the body segments are drawn, compared with other scenes.
    float widthScale(int pState) const { return mSettings.states()[pState].mLineWidth; }

    // The states of a scene follow each other during a performance. They change the settings of creatures and boundaries.

    int stateCount() const { return static_cast<int>(mSettings.states().size()); } ///< 0 before build()
    std::string stateName(int pState) const { return mSettings.states()[pState].mName; }
    float fadeTime(int pState) const { return mSettings.states()[pState].mFadeTime; } ///< seconds until this state is reached

    /// Changes the scene gradually from one state (pMix = 0) to another (pMix = 1).
    virtual void applyState(int pFromState, int pToState, float pMix) const;

    /// The file with the settings of this scene, in the folder "scenes". It is loaded each time the scene is built.
    std::string fileName() const;

    int creatureCount() const;

    /// Adds everything to the simulation, and replaces the settings of the simulation. Remove the existing creatures
    /// first. Throws a SerializeException if a file is missing or not valid. In this case, a part of the scene can exist already.
    /// pDataFolder contains the folders "creatures", "simulations" and "scenes".
    void build(const std::string& pDataFolder);

    static float width() { return 2.0f; }
    static float height() { return 1.6f; }

    static std::string trackBoundaryName(int pIndex) { return "trackBoundary" + std::to_string(pIndex); }
    static std::string segmentName(int pCreatureIndex, int pSegmentIndex);

    /// Empty outlines for persons that are switched off. pObstacles: creatures stay outside. Otherwise, they stay inside.
    static std::vector<Boundary> trackBoundaries(bool pObstacles);

    /// All scenes that were adapted so far.
    static std::vector<std::unique_ptr<Scene>> all();

protected:
    /// Values in the settings file that only this scene knows.
    virtual std::vector<SceneSettings::SpecialKey> specialKeys() const { return {}; }

    /// Creates everything else. The settings are loaded, and the boundaries exist.
    virtual void buildScene() = 0;

    /// Where a creature begins if the settings contain no area.
    virtual Vectorf<3> creaturePosition(int pCreatureIndex) const;

    /// Adds all creatures in the settings, with the values of the first state. They need at least pSegmentCount segments with
    /// the names "segment0", "segment1" and so on.
    void restoreCreatures(int pSegmentCount);

    /// Moves the end of each spring to where the spring wants it, beginning at the root. Longer springs are left out.
    static void straighten(const BodySegment& pSegment, float pMaxRestLength = 1e6f);

    SceneSettings mSettings;
};

} // namespace pl

} // namespace dab
