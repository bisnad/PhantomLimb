/** \file dab_pl_skeleton_tracker.cpp
*/

#include "dab_pl_skeleton_tracker.h"
#include "dab_pl_sim_body_simulation.h"

#include <regex>

using namespace dab;
using namespace dab::pl;

SkeletonTracker::SkeletonTracker()
{
    SkeletonTrackerSettings settings;
    settings.mPositionScale = Vectorf<3>(1.0f, -1.0f, 1.0f);
    settings.mPositionOffset = Vectorf<3>(0.0f, 1.0f, 0.0f);
    configure(0, settings);
}

SkeletonTrackerSettings*
SkeletonTracker::settings(int pTrackerId)
{
    const auto settings = mSettings.find(pTrackerId);
    return settings != mSettings.end() ? &settings->second : nullptr;
}

bool
SkeletonTracker::setFormat(int pTrackerId, const std::shared_ptr<const SkeletonFormat>& pFormat)
{
    SkeletonTrackerSettings* trackerSettings = settings(pTrackerId);
    if (trackerSettings == nullptr) return false;
    trackerSettings->mFormat = pFormat;

    // the skeletons of this tracker end where those of the next one start
    const int start = trackerSettings->mSkeletonIdOffset;
    for (const auto& skeleton : BodySimulation::get().skeletons())
    {
        bool ofOtherTracker = skeleton->id() < start;
        for (const auto& other : mSettings) ofOtherTracker = ofOtherTracker || (other.second.mSkeletonIdOffset > start && other.second.mSkeletonIdOffset <= skeleton->id());
        if (!ofOtherTracker) skeleton->setFormat(pFormat);
    }

    return true;
}

bool
SkeletonTracker::hasJoint(const std::string& pName) const
{
    for (const auto& settings : mSettings)
    {
        if (settings.second.mFormat->findJoint(pName) >= 0) return true;
    }
    return false;
}

bool
SkeletonTracker::receive(const std::string& pAddress, bool pValid, const std::vector<float>& pCoordinates)
{
    static const std::regex pattern("/tracker([0-9]{1,6})/skeleton([0-9]{1,6})");
    std::smatch match;
    if (!std::regex_match(pAddress, match, pattern)) return false;

    return receive(std::stoi(match[1]), std::stoi(match[2]), pValid, pCoordinates);
}

bool
SkeletonTracker::receive(int pTrackerId, int pSkeletonId, bool pValid, const std::vector<float>& pCoordinates)
{
    const SkeletonTrackerSettings* trackerSettings = settings(pTrackerId);
    if (trackerSettings == nullptr) return false;

    SkeletonTrackData data(trackerSettings->mFormat);
    data.mSkeletonId = trackerSettings->mSkeletonIdOffset + pSkeletonId;
    data.mValid = pValid && trackerSettings->mActive;

    if (data.mValid)
    {
        if (pCoordinates.size() != data.mPositions.size() * 3) return false;

        for (size_t jI = 0; jI < data.mPositions.size(); ++jI)
        {
            const Vectorf<3> position(pCoordinates[jI * 3], pCoordinates[jI * 3 + 1], pCoordinates[jI * 3 + 2]);
            data.mPositions[jI] = trackerSettings->mPositionOffset + position.cwiseProduct(trackerSettings->mPositionScale);
            if (trackerSettings->mXYFlipped) std::swap(data.mPositions[jI].x(), data.mPositions[jI].y());
        }
    }

    BodySimulation::get().updateSkeleton(data);

    return true;
}
