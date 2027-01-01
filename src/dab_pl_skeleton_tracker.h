/** \file dab_pl_skeleton_tracker.h
*/

#pragma once

#include "dab_pl_sim_skeleton_format.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// How the data of one tracking camera is converted to the coordinates of the simulation.
struct SkeletonTrackerSettings
{
    std::shared_ptr<const SkeletonFormat> mFormat = SkeletonFormat::standard(); ///< of the data. Use SkeletonTracker::setFormat() to change it
    bool mActive = true; ///< if false, the skeletons of this tracker are not visible
    int mSkeletonIdOffset = 0; ///< added to the ids, so that each tracker has its own skeletons
    Vectorf<3> mPositionScale = Vectorf<3>(1.0f, 1.0f, 1.0f);
    Vectorf<3> mPositionOffset = Vectorf<3>(0.0f, 0.0f, 0.0f); ///< added after scaling
    bool mXYFlipped = false; ///< exchanges x and y, after scale and offset
};

/// Passes the messages of the tracking software on to the skeletons in the BodySimulation.
///
/// It doesn't receive messages over the network itself.
class SkeletonTracker
{
public:
    /// Tracker 0 exists from the beginning. As in the original software, it turns y around: y = 1 - y.
    SkeletonTracker();

    /// Adds a tracker, or changes its settings.
    void configure(int pTrackerId, const SkeletonTrackerSettings& pSettings) { mSettings[pTrackerId] = pSettings; }

    /// Settings that can be changed. Returns nullptr if there is no tracker with this id.
    SkeletonTrackerSettings* settings(int pTrackerId);

    /// Also changes the existing skeletons of this tracker, so that creatures can be connected to them before the
    /// first data arrives. Returns false if there is no tracker with this id.
    bool setFormat(int pTrackerId, const std::shared_ptr<const SkeletonFormat>& pFormat);

    /// Whether one of the trackers has a joint with this name.
    bool hasJoint(const std::string& pName) const;

    /// pAddress has the form "/tracker0/skeleton1". pCoordinates contains x, y and z for each joint, in the
    /// order of the format. It can be empty if pValid is false.
    ///
    /// Returns false if the message is ignored, because the address or the number of coordinates is wrong,
    /// or because there is no such tracker.
    bool receive(const std::string& pAddress, bool pValid, const std::vector<float>& pCoordinates);
    bool receive(int pTrackerId, int pSkeletonId, bool pValid, const std::vector<float>& pCoordinates);

protected:
    std::map<int, SkeletonTrackerSettings> mSettings;
};

} // namespace pl

} // namespace dab
