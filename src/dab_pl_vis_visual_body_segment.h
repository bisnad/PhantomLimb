/** \file dab_pl_vis_visual_body_segment.h
*/

#pragma once

#include "dab_pl_vis_visual_object.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class BodySegment;
class CrossSection;

/// Shows a body segment as a tube around a smooth curve through its mass points.
/// If the segment has angled springs, the tube rolls with them, and two stripes along opposite sides show the twist.
/// It doesn't keep a pointer to the segment, because that can be deleted at any time.
class VisualBodySegment : public VisualObject
{
public:
    /// Number of parts of the tube for each spring.
    static const int sSubdivisionCount = 8;

    VisualBodySegment(const BodySegment& pSegment, const VisualStyle& pStyle);

    int segmentId() const { return mSegmentId; } ///< see BodySegment::id()
    const std::string& name() const { return mName; } ///< name of the body segment

    /// The smooth curve. Empty if the segment has no springs.
    const std::vector<Vectorf<3>>& positions() const { return mPositions; }

    /// Calculates the mesh. Attached segments start with the width of the segment they are attached to.
    void update(const BodySegment& pSegment, const CrossSection& pCrossSection);

    IndexRange longLines() const override { return mMesh.columnLines(); }
    IndexRange crossLines() const override { return mMesh.rowLines(); }

protected:
    /// The Y axis of the cross section in each row, from the frames of the springs. The roll changes evenly from the
    /// middle of one spring to the middle of the next.
    std::vector<Vectorf<3>> rollingNormals(const BodySegment& pSegment, const std::vector<Vectorf<3>>& pDirections) const;

    int mSegmentId;
    std::string mName;
    std::vector<Vectorf<3>> mPositions;
};

} // namespace pl

} // namespace dab
