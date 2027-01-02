/** \file dab_pl_vis_skeleton_renderer.cpp
*/

#include "dab_pl_vis_skeleton_renderer.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

bool
SkeletonRenderer::setup()
{
    return mShader.load("shaders/body.vert", "shaders/color.frag", "shaders/body_line.geom");
}

void
SkeletonRenderer::render(const BodySimulation& pSimulation)
{
    if (!mVisible) return;

    std::vector<glm::vec3> points;
    for (const auto& skeleton : pSimulation.skeletons())
    {
        if (!skeleton->active()) continue;

        for (const SkeletonFormat::Line& line : skeleton->format()->lines())
        {
            for (int joint : line)
            {
                const Vectorf<3>& position = skeleton->jointPosition(joint);
                points.push_back(glm::vec3(position.x(), position.y(), position.z()));
            }
        }
    }
    if (points.empty() || !mShader.isLoaded()) return;

    const int pointCount = static_cast<int>(points.size());
    const ofRectangle viewport = ofGetNativeViewport();
    mShader.begin();
    mShader.setUniform2f("viewportSize", viewport.width, viewport.height);
    mShader.setUniform1f("lineWidth", std::max(mLineWidth, 1.0f));
    mShader.setUniform4f("color", mColor);
    mLines.setVertexData(points.data(), pointCount, GL_STREAM_DRAW);
    mLines.draw(GL_LINES, 0, pointCount);
    mShader.end();
}
