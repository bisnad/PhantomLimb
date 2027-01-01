/** \file dab_pl_vis_visual_body_segment.cpp
*/

#include "dab_pl_vis_visual_body_segment.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_vis_cross_section.h"
#include "dab_pl_vis_curve_tools.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

const int VisualBodySegment::sSubdivisionCount;

VisualBodySegment::VisualBodySegment(const BodySegment& pSegment, const VisualStyle& pStyle)
: VisualObject(pStyle)
, mSegmentId(pSegment.id())
, mName(pSegment.name())
{}

std::vector<Vectorf<3>>
VisualBodySegment::rollingNormals(const BodySegment& pSegment, const std::vector<Vectorf<3>>& pDirections) const
{
    const std::vector<DirSpring*>& springs = pSegment.springs();
    const int springCount = static_cast<int>(springs.size());

    // the normal of a spring, turned the short way to the direction of the curve
    const auto normalAt = [&](int pSpringIndex, const Vectorf<3>& pDirection) -> Vectorf<3>
    {
        const DirSpring* spring = springs[pSpringIndex];
        return Eigen::Quaternionf::FromTwoVectors(spring->direction(), pDirection) * Vectorf<3>(spring->frame().col(1));
    };

    // roll between the springs at each joint. The tip has none.
    std::vector<float> rolls(springCount + 1, 0.0f);
    const AngleSpring* firstSpring = dynamic_cast<const AngleSpring*>(springs[0]);
    if (firstSpring != nullptr && firstSpring->firstPrevSpring() != nullptr) rolls[0] = firstSpring->twist();
    for (int sI = 1; sI < springCount; ++sI)
    {
        const Vectorf<3>& direction = pDirections[sI * sSubdivisionCount];
        const Vectorf<3> normal1 = normalAt(sI - 1, direction);
        const Vectorf<3> normal2 = normalAt(sI, direction);
        rolls[sI] = std::atan2(normal1.cross(normal2).dot(direction), normal1.dot(normal2));
    }

    std::vector<Vectorf<3>> normals;
    normals.reserve(pDirections.size());
    for (int r = 0; r < static_cast<int>(pDirections.size()); ++r)
    {
        const int springIndex = std::min(r / sSubdivisionCount, springCount - 1);
        const float offset = static_cast<float>(r - springIndex * sSubdivisionCount) / sSubdivisionCount - 0.5f; // from the middle
        const float roll = offset * (offset < 0.0f ? rolls[springIndex] : rolls[springIndex + 1]);
        normals.push_back(Eigen::AngleAxisf(roll, pDirections[r]) * normalAt(springIndex, pDirections[r]));
    }
    return normals;
}

void
VisualBodySegment::update(const BodySegment& pSegment, const CrossSection& pCrossSection)
{
    if (pSegment.springs().empty())
    {
        mPositions.clear();
        mMesh.clear();
        mStripeDistances.clear();
        return;
    }

    const unsigned int pointCount = static_cast<unsigned int>(pSegment.springs().size()) + 1;
    std::vector<Vectorf<3>> points;
    points.reserve(pointCount);
    for (unsigned int pI = 0; pI < pointCount; ++pI) points.push_back(pSegment.massPoint(pI)->position());

    std::vector<float> widths = pSegment.widthProfile();

    const BodyNode* prevNode = pSegment.node()->previousNode();
    if (prevNode != nullptr)
    {
        const std::vector<float>& prevWidths = prevNode->bodySegment()->widthProfile();
        const int attachmentIndex = pSegment.node()->attachmentIndex();
        if (attachmentIndex >= 0 && attachmentIndex < static_cast<int>(prevWidths.size())) widths[0] = prevWidths[attachmentIndex];
    }

    mPositions = CurveTools::smooth(points, sSubdivisionCount);
    widths = CurveTools::linear(widths, sSubdivisionCount);

    const int rowCount = static_cast<int>(mPositions.size());
    const int columnCount = pCrossSection.size();

    mMesh.resize(rowCount, columnCount, true);
    mStripeDistances.clear();
    if (mMesh.empty()) return;

    // the cross section lies in the x/y plane
    const Vectorf<3> sectionDir(0.0f, 0.0f, 1.0f);
    Vectorf<3> direction = sectionDir;
    std::vector<Vectorf<3>> directions;
    directions.reserve(rowCount);

    for (int r = 0; r < rowCount; ++r)
    {
        // The last row, and points at the same position, have the same direction as the row before.
        if (r + 1 < rowCount)
        {
            const Vectorf<3> difference = mPositions[r + 1] - mPositions[r];
            if (difference.norm() > 0.0f) direction = difference.normalized();
        }
        directions.push_back(direction);
    }

    // directed springs can't roll, and nothing rolls in planar space
    const std::vector<DirSpring*>& springs = pSegment.springs();
    const bool rolling = std::any_of(springs.begin(), springs.end(), [](const DirSpring* pSpring)
    {
        return pSpring->type() == SpringType::Angled && pSpring->space() == SimulationSpace::Spatial;
    });
    std::vector<Vectorf<3>> normals;
    if (rolling) normals = rollingNormals(pSegment, directions);

    for (int r = 0; r < rowCount; ++r)
    {
        Eigen::Matrix3f rotation;
        if (rolling) rotation << normals[r].cross(directions[r]), normals[r], directions[r];
        else rotation = Eigen::Quaternionf::FromTwoVectors(sectionDir, directions[r]).toRotationMatrix();
        const float width = widths[r] * mStyle.mWidthScale;

        for (int c = 0; c < columnCount; ++c)
        {
            const int vI = mMesh.vertexIndex(r, c);
            mMesh.positions()[vI] = mPositions[r] + rotation * pCrossSection.points()[c] * width;
            mMesh.normals()[vI] = rotation * pCrossSection.normals()[c];
        }
    }

    if (rolling)
    {
        // one stripe at the first column, the other one on the opposite side
        mStripeDistances.reserve(static_cast<size_t>(rowCount) * columnCount);
        for (int r = 0; r < rowCount; ++r)
        {
            for (int c = 0; c < columnCount; ++c)
            {
                const float position = 2.0f * c / columnCount; // 0 and 1: the stripes
                mStripeDistances.push_back(2.0f * std::min(position, std::min(std::abs(position - 1.0f), 2.0f - position)));
            }
        }
    }

    mMesh.setTexCoords(mStyle.mTextureOffset, mStyle.mTextureScale);
}
