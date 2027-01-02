/** \file dab_pl_vis_boundary_renderer.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_line_renderer.h"

namespace dab
{

namespace pl
{

class BodyVisualization;

/// Draws the boundaries in the BodyVisualization, with the current camera and blend settings of openFrameworks.
class BoundaryRenderer
{
public:
    /// Loads the shaders. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup();

    /// Draws the outlines of all active boundaries.
    void renderLines(const BodyVisualization& pVisualization, BodyRenderer::Output pOutput = BodyRenderer::Output::Color);

    /// Fills the boundaries with a visible region. The first boundary is drawn last, as in the original software.
    void renderRegions(const BodyVisualization& pVisualization, BodyRenderer::Output pOutput = BodyRenderer::Output::Color);

    bool linesVisible() const { return mLinesVisible; } ///< default: true
    void setLinesVisible(bool pVisible) { mLinesVisible = pVisible; }

    void setCollisionColor(const ofFloatColor& pColor) { mCollisionColor = pColor; }
    void setRepulsionColor(const ofFloatColor& pColor) { mRepulsionColor = pColor; }
    void setLineWidth(float pLineWidth) { mLineWidth = pLineWidth; } ///< in pixels

protected:
    bool mLinesVisible = true;
    LineRenderer mLineRenderer;
    ofShader mRegionShader;
    ofShader mRegionDepthShader;

    // values of the original software
    ofFloatColor mCollisionColor = ofFloatColor(1.0f, 1.0f, 0.0f);
    ofFloatColor mRepulsionColor = ofFloatColor(0.0f, 1.0f, 0.0f);
    float mLineWidth = 2.0f;
};

} // namespace pl

} // namespace dab
