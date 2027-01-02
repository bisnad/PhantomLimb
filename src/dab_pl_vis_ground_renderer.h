/** \file dab_pl_vis_ground_renderer.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_line_renderer.h"

#include <vector>

namespace dab
{

namespace pl
{

/// Draws a grid on everything that creatures can stand on: the floor of a box with friction, and the ground plane.
/// Uses the current camera and blend settings of openFrameworks.
class GroundRenderer
{
public:
    /// Loads the shaders. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup() { return mLineRenderer.setup(); }

    void render(BodyRenderer::Output pOutput = BodyRenderer::Output::Color);

protected:
    static void addFloor(std::vector<glm::vec3>& pPoints);
    static void addPlane(std::vector<glm::vec3>& pPoints);

    LineRenderer mLineRenderer;
    ofFloatColor mColor = ofFloatColor(0.27f);
    float mLineWidth = 1.0f; ///< in pixels
};

} // namespace pl

} // namespace dab
