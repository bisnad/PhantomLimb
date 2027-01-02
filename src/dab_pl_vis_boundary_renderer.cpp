/** \file dab_pl_vis_boundary_renderer.cpp
*/

#include "dab_pl_vis_boundary_renderer.h"
#include "dab_pl_vis_body_visualization.h"

#include <vector>

using namespace dab;
using namespace dab::pl;

bool
BoundaryRenderer::setup()
{
    bool success = mLineRenderer.setup();
    success = mRegionShader.load("shaders/body.vert", "shaders/color.frag") && success;
    return mRegionDepthShader.load("shaders/body.vert", "shaders/body_depth.frag") && success;
}

void
BoundaryRenderer::renderLines(const BodyVisualization& pVisualization, BodyRenderer::Output pOutput)
{
    if (!mLinesVisible) return;

    const auto render = [&](const std::vector<Vectorf<3>>& pLines, const ofFloatColor& pColor)
    {
        std::vector<glm::vec3> points;
        for (const Vectorf<3>& point : pLines) points.push_back(glm::vec3(point.x(), point.y(), point.z()));
        mLineRenderer.render(points, pColor, mLineWidth, pOutput);
    };

    for (const auto& boundary : pVisualization.visualBoundaries())
    {
        render(boundary->collisionLines(), mCollisionColor);
        render(boundary->repulsionLines(), mRepulsionColor);
    }
}

void
BoundaryRenderer::renderRegions(const BodyVisualization& pVisualization, BodyRenderer::Output pOutput)
{
    const bool depth = pOutput == BodyRenderer::Output::Depth;
    const ofShader& shader = depth ? mRegionDepthShader : mRegionShader;
    if (!shader.isLoaded()) return;

    const auto& boundaries = pVisualization.visualBoundaries();
    shader.begin();

    for (auto boundary = boundaries.rbegin(); boundary != boundaries.rend(); ++boundary)
    {
        if (!(*boundary)->regionVisible() || (*boundary)->regionOutline().empty()) continue;

        // splits the region into triangles
        ofPath path;
        path.setMode(ofPath::POLYLINES);
        path.setPolyWindingMode(OF_POLY_WINDING_ODD);
        for (const Vectorf<3>& point : (*boundary)->regionOutline()) path.lineTo(point.x(), point.y(), point.z());
        path.close();

        const std::array<float, 4>& color = (*boundary)->regionColor();
        if (!depth) shader.setUniform4f("color", color[0], color[1], color[2], color[3]);
        path.getTessellation().draw();
    }

    shader.end();
}
