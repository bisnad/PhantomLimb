/** \file dab_pl_vis_visual_object.h
*/

#pragma once

#include "dab_pl_vis_grid_mesh.h"

#include <array>

namespace dab
{

namespace pl
{

/// The look of a body segment or wing. Changes take effect with the next update of the visualization.
struct VisualStyle
{
    std::array<float, 4> mColor = { { 0.0f, 0.0f, 0.0f, 1.0f } }; ///< red, green, blue, alpha
    Vectorf<2> mTextureOffset = Vectorf<2>(0.0f, 0.0f);
    Vectorf<2> mTextureScale = Vectorf<2>(1.0f, 1.0f); ///< step between neighbouring vertices
    float mTextureColorScale = 1.0f; ///< influence of the texture on the color. 0: none, 1: full
    float mTextureAlphaScale = 1.0f; ///< influence of the texture on the transparency. 0: none, 1: full
    float mWidthScale = 1.0f; ///< only used by segments
    float mTwistStripeScale = 0.8f; ///< visibility of the stripes on segments that can twist. 0: none, 1: full
};

/// Base class for the visible parts of a creature.
class VisualObject
{
public:
    explicit VisualObject(const VisualStyle& pStyle)
    : mStyle(pStyle)
    {}

    virtual ~VisualObject() {}

    VisualObject(const VisualObject& pObject) = delete;
    VisualObject& operator=(const VisualObject& pObject) = delete;

    VisualStyle& style() { return mStyle; }
    const VisualStyle& style() const { return mStyle; }

    /// Empty if there is nothing to draw.
    const GridMesh& mesh() const { return mMesh; }

    /// Distance of each vertex from the closest stripe that shows the twist. 0: on a stripe, 1: in the middle
    /// between both. Empty if there are no stripes.
    const std::vector<float>& stripeDistances() const { return mStripeDistances; }

    IndexRange surface() const { return mMesh.triangles(); }
    virtual IndexRange longLines() const = 0; ///< lines along the body
    virtual IndexRange crossLines() const = 0; ///< lines across the body

protected:
    VisualStyle mStyle;
    GridMesh mMesh;
    std::vector<float> mStripeDistances;
};

} // namespace pl

} // namespace dab
