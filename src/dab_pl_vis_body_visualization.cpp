/** \file dab_pl_vis_body_visualization.cpp
*/

#include "dab_pl_vis_body_visualization.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>
#include <map>
#include <regex>
#include <utility>

using namespace dab;
using namespace dab::pl;

void
BodyVisualization::update()
{
    updateSegments();
    updateWings();
    updateBoundaries();
}

void
BodyVisualization::setTextureVisible(bool pVisible)
{
    const float scale = pVisible ? 1.0f : 0.0f;
    mDefaultSegmentStyle.mTextureColorScale = scale;
    mDefaultWingStyle.mTextureColorScale = scale;
    for (const auto& segment : mVisualBodySegments) segment->style().mTextureColorScale = scale;
    for (const auto& wing : mVisualBodyWings) wing->style().mTextureColorScale = scale;
}

void
BodyVisualization::updateSegments()
{
    std::map<int, std::unique_ptr<VisualBodySegment>> oldSegments;
    for (std::unique_ptr<VisualBodySegment>& visualSegment : mVisualBodySegments)
    {
        const int id = visualSegment->segmentId();
        oldSegments[id] = std::move(visualSegment);
    }
    mVisualBodySegments.clear();

    for (const BodySegment* segment : BodySimulation::get().bodySegments())
    {
        std::unique_ptr<VisualBodySegment> visualSegment = std::move(oldSegments[segment->id()]);
        if (visualSegment == nullptr) visualSegment.reset(new VisualBodySegment(*segment, mDefaultSegmentStyle));

        visualSegment->update(*segment, mCrossSection);
        mVisualBodySegments.push_back(std::move(visualSegment));
    }

    // visual segments that are left in oldSegments are deleted here
}

void
BodyVisualization::updateWings()
{
    if (mVisualBodyWings.empty()) return;

    std::map<int, const VisualBodySegment*> segments;
    for (const std::unique_ptr<VisualBodySegment>& visualSegment : mVisualBodySegments) segments[visualSegment->segmentId()] = visualSegment.get();

    for (std::unique_ptr<VisualBodyWing>& wing : mVisualBodyWings)
    {
        std::vector<const VisualBodySegment*> wingSegments;
        const std::vector<int> segmentIds = wing->segmentIds();

        for (int id : segmentIds)
        {
            auto segment = segments.find(id);
            if (segment != segments.end()) wingSegments.push_back(segment->second);
            else wing->removeSegment(id);
        }

        wing->update(wingSegments);
    }

    mVisualBodyWings.erase(std::remove_if(mVisualBodyWings.begin(), mVisualBodyWings.end(),
        [](const std::unique_ptr<VisualBodyWing>& pWing) { return pWing->segmentIds().size() < 2; }), mVisualBodyWings.end());
}

void
BodyVisualization::updateBoundaries()
{
    std::map<std::string, std::unique_ptr<VisualBoundary>> oldBoundaries;
    for (std::unique_ptr<VisualBoundary>& visualBoundary : mVisualBoundaries)
    {
        const std::string name = visualBoundary->boundaryName();
        oldBoundaries[name] = std::move(visualBoundary);
    }
    mVisualBoundaries.clear();

    for (const Boundary* boundary : BodySimulation::get().boundaries())
    {
        std::unique_ptr<VisualBoundary> visualBoundary = std::move(oldBoundaries[boundary->name()]);
        if (visualBoundary == nullptr)
        {
            visualBoundary.reset(new VisualBoundary(boundary->name()));
            visualBoundary->setRegionColor(mDefaultRegionColor);
        }

        visualBoundary->update(*boundary);
        mVisualBoundaries.push_back(std::move(visualBoundary));
    }
}

VisualBoundary*
BodyVisualization::visualBoundary(const std::string& pBoundaryName) const
{
    for (const std::unique_ptr<VisualBoundary>& visualBoundary : mVisualBoundaries)
    {
        if (visualBoundary->boundaryName() == pBoundaryName) return visualBoundary.get();
    }

    return nullptr;
}

VisualBodySegment*
BodyVisualization::visualBodySegment(const std::string& pSegmentName) const
{
    for (const std::unique_ptr<VisualBodySegment>& visualSegment : mVisualBodySegments)
    {
        if (visualSegment->name() == pSegmentName) return visualSegment.get();
    }

    return nullptr;
}

std::vector<VisualBodySegment*>
BodyVisualization::visualBodySegments(const std::string& pNamePattern) const
{
    std::vector<VisualBodySegment*> result;

    try
    {
        const std::regex pattern(pNamePattern);

        for (const std::unique_ptr<VisualBodySegment>& visualSegment : mVisualBodySegments)
        {
            if (std::regex_search(visualSegment->name(), pattern)) result.push_back(visualSegment.get());
        }
    }
    catch (const std::regex_error&)
    {
        result.clear();
    }

    return result;
}

VisualBodyWing*
BodyVisualization::visualBodyWing(const std::vector<std::string>& pSegmentNames) const
{
    for (const std::unique_ptr<VisualBodyWing>& wing : mVisualBodyWings)
    {
        if (wing->segmentNames() == pSegmentNames) return wing.get();
    }

    return nullptr;
}

std::vector<VisualBodyWing*>
BodyVisualization::visualBodyWings(const std::string& pNamePattern) const
{
    std::vector<VisualBodyWing*> result;

    try
    {
        const std::regex pattern(pNamePattern);

        for (const std::unique_ptr<VisualBodyWing>& wing : mVisualBodyWings)
        {
            const std::vector<std::string>& names = wing->segmentNames();
            if (std::any_of(names.begin(), names.end(), [&](const std::string& pName) { return std::regex_search(pName, pattern); })) result.push_back(wing.get());
        }
    }
    catch (const std::regex_error&)
    {
        result.clear();
    }

    return result;
}

int
BodyVisualization::wingIndex(const std::vector<BodySegment*>& pSegments) const
{
    std::vector<int> ids;
    for (const BodySegment* segment : pSegments) ids.push_back(segment->id());

    for (size_t wI = 0; wI < mVisualBodyWings.size(); ++wI)
    {
        if (mVisualBodyWings[wI]->segmentIds() == ids) return static_cast<int>(wI);
    }

    return -1;
}

VisualBodyWing*
BodyVisualization::addWing(const std::vector<BodySegment*>& pSegments)
{
    if (pSegments.size() < 2) return nullptr;

    const int index = wingIndex(pSegments);
    if (index >= 0) return mVisualBodyWings[index].get();

    mVisualBodyWings.emplace_back(new VisualBodyWing(pSegments, mDefaultWingStyle));
    return mVisualBodyWings.back().get();
}

void
BodyVisualization::removeWing(const std::vector<BodySegment*>& pSegments)
{
    const int index = wingIndex(pSegments);
    if (index >= 0) mVisualBodyWings.erase(mVisualBodyWings.begin() + index);
}
