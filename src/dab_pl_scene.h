/** \file dab_pl_scene.h
*/

#pragma once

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

    /// How visible a body segment is, between 0 (not drawn) and 1. Scenes without states have only state 0.
    virtual float segmentAlpha(const std::string& pSegmentName, int pState) const { return 1.0f; }

    /// How wide the body segments are drawn, compared with other scenes.
    virtual float widthScale(int pState) const { return 1.0f; }

    // The states of a scene follow each other during a performance. They change the settings of creatures and boundaries.

    virtual int stateCount() const { return 0; } ///< 0: the scene has no states
    virtual std::string stateName(int pState) const { return ""; }
    virtual float fadeTime(int pState) const { return 0.0f; } ///< seconds until this state is reached

    /// Changes the scene gradually from one state (pMix = 0) to another (pMix = 1).
    virtual void applyState(int pFromState, int pToState, float pMix) const {}

    /// pDataFolder contains the folders "creatures", "simulations" and "scenes".
    /// Adds everything to the simulation, and replaces the settings of the simulation. Remove the existing creatures
    /// first. Throws a SerializeException if a file is missing. In this case, a part of the scene can exist already.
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
    virtual void buildScene(const std::string& pDataFolder) = 0;

    /// An outer boundary as high as the stage that has no effect yet.
    static Boundary stageBoundary(const std::string& pName, float pMinX, float pMaxX);

    static void addTrackBoundaries(bool pObstacles);

    /// For all length motors of a segment. The rest length of a spring is the maximum multiplied with the activity of the
    /// motor, which is 0.5 if its neuron gets no input.
    static void setMaxMotorLength(BodySegment& pSegment, float pMaxLength);

    /// Moves the end of each spring to where the spring wants it, beginning at the root. Longer springs are left out.
    static void straighten(const BodySegment& pSegment, float pMaxRestLength = 1e6f);
};

} // namespace pl

} // namespace dab
