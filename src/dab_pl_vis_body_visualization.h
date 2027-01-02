/** \file dab_pl_vis_body_visualization.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_vis_cross_section.h"
#include "dab_pl_vis_visual_body_segment.h"
#include "dab_pl_vis_visual_body_wing.h"
#include "dab_pl_vis_visual_boundary.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class BodySegment;

/// Calculates what the creatures look like. Use BodyRenderer to draw them.
///
/// There is one visual segment for each segment in the BodySimulation. Visual segments are created and
/// deleted by update(). Wings are created with addWing(), and deleted when fewer than two of their
/// segments are left. Each boundary in the BodySimulation has a visual boundary, which update() creates
/// and deletes. Use BoundaryRenderer to draw them.
///
/// Functions that search for a segment or wing return nullptr or an empty list if there is no match.
/// Name patterns are regular expressions.
class BodyVisualization : public Singleton<BodyVisualization>
{
public:
    /// Call this after BodySimulation::update().
    void update();
    void updateBoundaries(); ///< only adds and updates the visual boundaries

    /// The outline of all segments.
    const CrossSection& crossSection() const { return mCrossSection; }
    void setCrossSection(const CrossSection& pCrossSection) { mCrossSection = pCrossSection; }

    /// The look of new segments and wings. Doesn't change existing ones.
    VisualStyle& defaultSegmentStyle() { return mDefaultSegmentStyle; }
    VisualStyle& defaultWingStyle() { return mDefaultWingStyle; }

    /// The textures of all existing and new segments and wings.
    bool textureVisible() const { return mDefaultSegmentStyle.mTextureColorScale > 0.0f; }
    void setTextureVisible(bool pVisible);

    /// The color of the filled regions of new boundaries. Default: black
    const std::array<float, 4>& defaultRegionColor() const { return mDefaultRegionColor; }
    void setDefaultRegionColor(const std::array<float, 4>& pColor) { mDefaultRegionColor = pColor; }

    /// In the same order as BodySimulation::bodySegments().
    const std::vector<std::unique_ptr<VisualBodySegment>>& visualBodySegments() const { return mVisualBodySegments; }
    VisualBodySegment* visualBodySegment(const std::string& pSegmentName) const;
    std::vector<VisualBodySegment*> visualBodySegments(const std::string& pNamePattern) const;

    const std::vector<std::unique_ptr<VisualBodyWing>>& visualBodyWings() const { return mVisualBodyWings; }
    VisualBodyWing* visualBodyWing(const std::vector<std::string>& pSegmentNames) const;
    std::vector<VisualBodyWing*> visualBodyWings(const std::string& pNamePattern) const; ///< at least one segment must match

    /// The order of the segments matters. Returns the existing wing if there is one between these segments
    /// already, and nullptr if there are fewer than two segments.
    VisualBodyWing* addWing(const std::vector<BodySegment*>& pSegments);
    void removeWing(const std::vector<BodySegment*>& pSegments);

    /// In the same order as BodySimulation::boundaries().
    const std::vector<std::unique_ptr<VisualBoundary>>& visualBoundaries() const { return mVisualBoundaries; }
    VisualBoundary* visualBoundary(const std::string& pBoundaryName) const;

protected:
    int wingIndex(const std::vector<BodySegment*>& pSegments) const; ///< -1 if there is no match

    void updateSegments();
    void updateWings();

    CrossSection mCrossSection;
    VisualStyle mDefaultSegmentStyle;
    VisualStyle mDefaultWingStyle;
    std::array<float, 4> mDefaultRegionColor{ { 0.0f, 0.0f, 0.0f, 1.0f } };
    std::vector<std::unique_ptr<VisualBodySegment>> mVisualBodySegments;
    std::vector<std::unique_ptr<VisualBodyWing>> mVisualBodyWings;
    std::vector<std::unique_ptr<VisualBoundary>> mVisualBoundaries;
};

} // namespace pl

} // namespace dab
