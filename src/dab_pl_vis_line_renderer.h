/** \file dab_pl_vis_line_renderer.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_body_renderer.h"

#include <vector>

namespace dab
{

namespace pl
{

/// Draws lines in one color, with the current camera and blend settings of openFrameworks.
class LineRenderer
{
public:
    /// Loads the shaders. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup();

    /// Two points for each line. The width is in pixels, and at least one.
    void render(const std::vector<glm::vec3>& pPoints, const ofFloatColor& pColor, float pLineWidth, BodyRenderer::Output pOutput = BodyRenderer::Output::Color);

protected:
    ofShader mColorShader;
    ofShader mDepthShader;
    ofVbo mLines;
};

} // namespace pl

} // namespace dab
