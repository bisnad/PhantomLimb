/** \file dab_pl_vis_line_renderer.cpp
*/

#include "dab_pl_vis_line_renderer.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

bool
LineRenderer::setup()
{
    const bool success = mColorShader.load("shaders/body.vert", "shaders/color.frag", "shaders/body_line.geom");
    return mDepthShader.load("shaders/body.vert", "shaders/body_depth.frag", "shaders/body_line.geom") && success;
}

void
LineRenderer::render(const std::vector<glm::vec3>& pPoints, const ofFloatColor& pColor, float pLineWidth, BodyRenderer::Output pOutput)
{
    const bool depth = pOutput == BodyRenderer::Output::Depth;
    const ofShader& shader = depth ? mDepthShader : mColorShader;
    if (pPoints.empty() || !shader.isLoaded()) return;

    const int pointCount = static_cast<int>(pPoints.size());
    const ofRectangle viewport = ofGetNativeViewport();
    shader.begin();
    shader.setUniform2f("viewportSize", viewport.width, viewport.height);
    shader.setUniform1f("lineWidth", std::max(pLineWidth, 1.0f));
    if (!depth) shader.setUniform4f("color", pColor);
    mLines.setVertexData(pPoints.data(), pointCount, GL_STREAM_DRAW);
    mLines.draw(GL_LINES, 0, pointCount);
    shader.end();
}
