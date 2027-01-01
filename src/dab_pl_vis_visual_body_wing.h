/** \file dab_pl_vis_visual_body_wing.h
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
class VisualBodySegment;

/// A smooth surface that is spanned between two or more body segments. Wings are not affected by the
/// light, so their mesh has no normals (they are zero).
class VisualBodyWing : public VisualObject
{
public:
    /// Number of parts of the surface between two segments.
    static const int sSubdivisionCount = 8;

    VisualBodyWing(const std::vector<BodySegment*>& pSegments, const VisualStyle& pStyle);

    const std::vector<int>& segmentIds() const { return mSegmentIds; } ///< see BodySegment::id()
    const std::vector<std::string>& segmentNames() const { return mSegmentNames; }

    /// Use this if a segment doesn't exist any more.
    void removeSegment(int pSegmentId);

    /// Calculates the mesh. The visual segments must be up to date, and have the order of segmentIds().
    /// If a segment is shorter than the others, its tip is connected to the remaining part of them.
    void update(const std::vector<const VisualBodySegment*>& pVisualSegments);

    // the rows of the mesh are parallel to the segments
    IndexRange longLines() const override { return mMesh.rowLines(); }
    IndexRange crossLines() const override { return mMesh.columnLines(); }

protected:
    std::vector<int> mSegmentIds;
    std::vector<std::string> mSegmentNames;
};

} // namespace pl

} // namespace dab
