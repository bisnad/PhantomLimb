/** \file dab_pl_vis_skeleton_renderer.cpp
*/

#include "dab_pl_vis_skeleton_renderer.h"
#include "dab_pl_sim_body_simulation.h"

using namespace dab;
using namespace dab::pl;

bool
SkeletonRenderer::setup()
{
    return mLineRenderer.setup();
}

void
SkeletonRenderer::render(const BodySimulation& pSimulation, BodyRenderer::Output pOutput)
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
    mLineRenderer.render(points, mColor, mLineWidth, pOutput);
}
