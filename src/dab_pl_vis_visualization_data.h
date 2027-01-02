/** \file dab_pl_vis_visualization_data.h
*/

#pragma once

#include "dab_pl_vis_render_settings.h"
#include "dab_pl_vis_visual_object.h"

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace dab
{

namespace pl
{

/// The filled area of a boundary.
struct RegionData
{
    std::string mBoundary;
    bool mVisible = false;
    std::array<float, 4> mColor = { { 0.0f, 0.0f, 0.0f, 1.0f } };
};

/// The content of a visualization file: the look of all body segments, wings and boundaries, and how they are drawn.
struct VisualizationData
{
    RenderSettings mSettings;
    bool mLightKnown = false; ///< missing in older files, like the regions
    VisualStyle mDefaultSegmentStyle;
    VisualStyle mDefaultWingStyle;
    std::vector<Vectorf<3>> mCrossSection;
    std::vector<std::pair<std::string, VisualStyle>> mSegments; ///< with their names
    std::vector<std::pair<std::vector<std::string>, VisualStyle>> mWings; ///< with the names of their segments
    std::vector<RegionData> mRegions;
};

} // namespace pl

} // namespace dab
