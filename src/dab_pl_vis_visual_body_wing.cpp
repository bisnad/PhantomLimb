/** \file dab_pl_vis_visual_body_wing.cpp
*/

#include "dab_pl_vis_visual_body_wing.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_vis_curve_tools.h"
#include "dab_pl_vis_visual_body_segment.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

const int VisualBodyWing::sSubdivisionCount;

VisualBodyWing::VisualBodyWing(const std::vector<BodySegment*>& pSegments, const VisualStyle& pStyle)
: VisualObject(pStyle)
{
    for (const BodySegment* segment : pSegments)
    {
        mSegmentIds.push_back(segment->id());
        mSegmentNames.push_back(segment->name());
    }
}

void
VisualBodyWing::removeSegment(int pSegmentId)
{
    for (size_t sI = mSegmentIds.size(); sI-- > 0;)
    {
        if (mSegmentIds[sI] != pSegmentId) continue;
        mSegmentIds.erase(mSegmentIds.begin() + sI);
        mSegmentNames.erase(mSegmentNames.begin() + sI);
    }
}

void
VisualBodyWing::update(const std::vector<const VisualBodySegment*>& pVisualSegments)
{
    size_t columnCount = 0;
    bool drawable = pVisualSegments.size() >= 2;
    for (const VisualBodySegment* segment : pVisualSegments)
    {
        columnCount = std::max(columnCount, segment->positions().size());
        if (segment->positions().empty()) drawable = false;
    }

    if (!drawable)
    {
        mMesh.clear();
        return;
    }

    const int rowCount = CurveTools::pointCount(static_cast<int>(pVisualSegments.size()), sSubdivisionCount);
    mMesh.resize(rowCount, static_cast<int>(columnCount), false);

    // each column is a curve from the first to the last segment
    std::vector<Vectorf<3>> points(pVisualSegments.size());
    for (size_t c = 0; c < columnCount; ++c)
    {
        for (size_t sI = 0; sI < points.size(); ++sI)
        {
            const std::vector<Vectorf<3>>& positions = pVisualSegments[sI]->positions();
            points[sI] = positions[std::min(c, positions.size() - 1)];
        }

        const std::vector<Vectorf<3>> curve = CurveTools::smooth(points, sSubdivisionCount);
        for (int r = 0; r < rowCount; ++r) mMesh.positions()[mMesh.vertexIndex(r, static_cast<int>(c))] = curve[r];
    }

    mMesh.setTexCoords(mStyle.mTextureOffset, mStyle.mTextureScale);
}
