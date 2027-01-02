/** \file dab_pl_vis_boundary_renderer.cpp
*/

#include "dab_pl_vis_boundary_renderer.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

bool
BoundaryRenderer::setup()
{
    const bool success = mLineShader.load("shaders/body.vert", "shaders/color.frag", "shaders/body_line.geom");
    return mRegionShader.load("shaders/body.vert", "shaders/color.frag") && success;
}

void
BoundaryRenderer::renderLines(const BodyVisualization& pVisualization)
{
    if (!mLinesVisible || !mLineShader.isLoaded()) return;

    const ofRectangle viewport = ofGetNativeViewport();
    mLineShader.begin();
    mLineShader.setUniform2f("viewportSize", viewport.width, viewport.height);
    mLineShader.setUniform1f("lineWidth", std::max(mLineWidth, 1.0f));

    for (const auto& boundary : pVisualization.visualBoundaries())
    {
        renderLines(boundary->collisionLines(), mCollisionColor);
        renderLines(boundary->repulsionLines(), mRepulsionColor);
    }

    mLineShader.end();
}

void
BoundaryRenderer::renderLines(const std::vector<Vectorf<3>>& pLines, const ofFloatColor& pColor)
{
    if (pLines.empty()) return;

    const int pointCount = static_cast<int>(pLines.size());
    mLineShader.setUniform4f("color", pColor);
    mLines.setVertexData(pLines.data()->data(), 3, pointCount, GL_STREAM_DRAW);
    mLines.draw(GL_LINES, 0, pointCount);
}

void
BoundaryRenderer::renderRegions(const BodyVisualization& pVisualization)
{
    if (!mRegionShader.isLoaded()) return;

    const auto& boundaries = pVisualization.visualBoundaries();
    mRegionShader.begin();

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
        mRegionShader.setUniform4f("color", color[0], color[1], color[2], color[3]);
        path.getTessellation().draw();
    }

    mRegionShader.end();
}
