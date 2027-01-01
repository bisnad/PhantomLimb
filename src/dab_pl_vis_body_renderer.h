/** \file dab_pl_vis_body_renderer.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_image_list.h"
#include "dab_pl_vis_render_settings.h"
#include "dab_pl_vis_visual_object.h"

#include <map>

namespace dab
{

namespace pl
{

class BodyVisualization;

/// Values of the original software.
struct LightSettings
{
    glm::vec3 mPosition = glm::vec3(1.0f, 1.0f, 0.0f); ///< relative to the camera
    float mDiffuseScale = 0.5f;
    float mAmbientScale = 0.2f;
    float mSpecularScale = 0.5f;
    float mSpecularPow = 20.0f; ///< with larger values, highlights are smaller
};

/// Draws the BodyVisualization with OpenGL 3.2 or newer.
///
/// The render functions use the current camera and the current blend and depth settings of openFrameworks.
/// They draw wings first, and then segments. They can be called several times for each update().
class BodyRenderer
{
public:
    enum class Output
    {
        Color,
        Depth ///< the red channel contains the distance from the camera
    };

    /// Loads the shaders and the default textures. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup();

    /// Sends the meshes to the graphics card. Call this after BodyVisualization::update().
    void update(const BodyVisualization& pVisualization);

    void renderSurface(Output pOutput = Output::Color);
    void renderLongWire(float pLineWidthScale = 1.0f, Output pOutput = Output::Color); ///< lines along the body
    void renderTransWire(float pLineWidthScale = 1.0f, Output pOutput = Output::Color); ///< lines across the body

    LightSettings& light() { return mLight; }

    ImageList& segmentImages() { return mSegmentImages; }
    ImageList& wingImages() { return mWingImages; }

    /// In pixels. Lines are at least one pixel wide.
    void setSegmentLineWidth(float pLineWidth) { mSegmentLineWidth = pLineWidth; }
    void setWingLineWidth(float pLineWidth) { mWingLineWidth = pLineWidth; }

    /// Line widths and images. Images are loaded from data/textures. If one is missing, it is left out.
    void applySettings(const RenderSettings& pSettings);
    void gatherSettings(RenderSettings& pSettings) const;

protected:
    /// What the graphics card needs to draw an object.
    struct DrawItem
    {
        ofVbo mVbo;
        unsigned int mVersion = 0; ///< of the indices in the VBO
        bool mUsed = false; ///< only used within updateItems()
        VisualStyle mStyle;
        IndexRange mSurface;
        IndexRange mLongLines;
        IndexRange mCrossLines;
    };

    using DrawItems = std::map<const VisualObject*, DrawItem>;

    /// Objects that are not in pObjects any more are removed from pItems.
    template<typename ObjectList> static void updateItems(const ObjectList& pObjects, DrawItems& pItems, std::vector<DrawItem*>& pOrder);

    void render(IndexRange DrawItem::* pRange, int pDrawMode, float pLineWidthScale, Output pOutput);
    void render(const std::vector<DrawItem*>& pItems, const ofShader& pShader, const ImageList& pImages, IndexRange DrawItem::* pRange, int pDrawMode, float pLineWidth);

    ofShader mSegmentShader;
    ofShader mWingShader;
    ofShader mSegmentLineShader;
    ofShader mWingLineShader;
    ofShader mDepthShader;
    ofShader mDepthLineShader;

    LightSettings mLight;
    ImageList mSegmentImages;
    ImageList mWingImages;
    float mSegmentLineWidth = 1.0f;
    float mWingLineWidth = 0.1f;

    DrawItems mSegmentItems;
    DrawItems mWingItems;
    std::vector<DrawItem*> mSegmentOrder;
    std::vector<DrawItem*> mWingOrder;
};

} // namespace pl

} // namespace dab
