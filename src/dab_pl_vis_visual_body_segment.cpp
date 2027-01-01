/** \file dab_pl_vis_visual_body_segment.cpp
*/

#include "dab_pl_vis_visual_body_segment.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_vis_cross_section.h"
#include "dab_pl_vis_curve_tools.h"

using namespace dab;
using namespace dab::pl;

const int VisualBodySegment::sSubdivisionCount;

VisualBodySegment::VisualBodySegment(const BodySegment& pSegment, const VisualStyle& pStyle)
: VisualObject(pStyle)
, mSegmentId(pSegment.id())
, mName(pSegment.name())
{}

void
VisualBodySegment::update(const BodySegment& pSegment, const CrossSection& pCrossSection)
{
    if (pSegment.springs().empty())
    {
        mPositions.clear();
        mMesh.clear();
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
    if (mMesh.empty()) return;

    // the cross section lies in the x/y plane
    const Vectorf<3> sectionDir(0.0f, 0.0f, 1.0f);
    Vectorf<3> direction = sectionDir;

    for (int r = 0; r < rowCount; ++r)
    {
        // The last row, and points at the same position, have the same direction as the row before.
        if (r + 1 < rowCount)
        {
            const Vectorf<3> difference = mPositions[r + 1] - mPositions[r];
            if (difference.norm() > 0.0f) direction = difference.normalized();
        }

        const Eigen::Matrix3f rotation = Eigen::Quaternionf::FromTwoVectors(sectionDir, direction).toRotationMatrix();
        const float width = widths[r] * mStyle.mWidthScale;

        for (int c = 0; c < columnCount; ++c)
        {
            const int vI = mMesh.vertexIndex(r, c);
            mMesh.positions()[vI] = mPositions[r] + rotation * pCrossSection.points()[c] * width;
            mMesh.normals()[vI] = rotation * pCrossSection.normals()[c];
        }
    }

    mMesh.setTexCoords(mStyle.mTextureOffset, mStyle.mTextureScale);
}
