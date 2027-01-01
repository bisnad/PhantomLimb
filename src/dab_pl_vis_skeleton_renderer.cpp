/** \file dab_pl_vis_skeleton_renderer.cpp
*/

#include "dab_pl_vis_skeleton_renderer.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

/// The lines of the original software. They are not the same as the bones of the skeleton.
const SkeletonJoint sLines[][2] = {
    { SkeletonJoint::Neck, SkeletonJoint::Head },
    { SkeletonJoint::Torso, SkeletonJoint::LeftShoulder },
    { SkeletonJoint::LeftShoulder, SkeletonJoint::LeftElbow },
    { SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand },
    { SkeletonJoint::Torso, SkeletonJoint::RightShoulder },
    { SkeletonJoint::RightShoulder, SkeletonJoint::RightElbow },
    { SkeletonJoint::RightElbow, SkeletonJoint::RightHand },
    { SkeletonJoint::Torso, SkeletonJoint::LeftHip },
    { SkeletonJoint::LeftHip, SkeletonJoint::LeftKnee },
    { SkeletonJoint::LeftKnee, SkeletonJoint::LeftFoot },
    { SkeletonJoint::Torso, SkeletonJoint::RightHip },
    { SkeletonJoint::RightHip, SkeletonJoint::RightKnee },
    { SkeletonJoint::RightKnee, SkeletonJoint::RightFoot },
    { SkeletonJoint::LeftShoulder, SkeletonJoint::RightShoulder },
    { SkeletonJoint::LeftHip, SkeletonJoint::RightHip } };

} // namespace

bool
SkeletonRenderer::setup()
{
    return mShader.load("shaders/body.vert", "shaders/color.frag", "shaders/body_line.geom");
}

void
SkeletonRenderer::render(const BodySimulation& pSimulation)
{
    std::vector<glm::vec3> points;
    for (const auto& skeleton : pSimulation.skeletons())
    {
        if (!skeleton->active()) continue;

        for (const auto& line : sLines)
        {
            for (SkeletonJoint joint : line)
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
