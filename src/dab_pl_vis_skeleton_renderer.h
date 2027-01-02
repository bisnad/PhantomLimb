/** \file dab_pl_vis_skeleton_renderer.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_line_renderer.h"

namespace dab
{

namespace pl
{

class BodySimulation;

/// Draws the active skeletons as lines, with the current camera and blend settings of openFrameworks.
class SkeletonRenderer
{
public:
    /// Loads the shader. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup();

    void render(const BodySimulation& pSimulation, BodyRenderer::Output pOutput = BodyRenderer::Output::Color);

    bool visible() const { return mVisible; } ///< default: true
    void setVisible(bool pVisible) { mVisible = pVisible; }

    /// The original software used black lines on a bright background.
    void setColor(const ofFloatColor& pColor) { mColor = pColor; }
    void setLineWidth(float pLineWidth) { mLineWidth = pLineWidth; } ///< in pixels

protected:
    bool mVisible = true;
    LineRenderer mLineRenderer;
    ofFloatColor mColor = ofFloatColor(1.0f, 1.0f, 1.0f, 0.5f);
    float mLineWidth = 2.0f;
};

} // namespace pl

} // namespace dab
