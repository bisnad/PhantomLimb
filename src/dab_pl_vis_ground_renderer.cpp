/** \file dab_pl_vis_ground_renderer.cpp
*/

#include "dab_pl_vis_ground_renderer.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab;
using namespace dab::pl;

void
GroundRenderer::render() const
{
    renderFloor();
    renderPlane();
}

void
GroundRenderer::renderFloor() const
{
    const Boundary* box = BodySimulation::get().boundary("box");
    if (box == nullptr || !box->rubs()) return;

    const Vectorf<2>& min = box->collisionContour().min();
    const Vectorf<2>& max = box->collisionContour().max();
    const int count = 20;
    ofSetColor(mColor);
    for (int i = 0; i <= count; ++i)
    {
        const float x = ofLerp(min.x(), max.x(), i / static_cast<float>(count));
        const float z = ofLerp(box->minDepth(), box->maxDepth(), i / static_cast<float>(count));
        ofDrawLine(glm::vec3(x, min.y(), box->minDepth()), glm::vec3(x, min.y(), box->maxDepth()));
        ofDrawLine(glm::vec3(min.x(), min.y(), z), glm::vec3(max.x(), min.y(), z));
    }
}

void
GroundRenderer::renderPlane() const
{
    const Ground& ground = SpringSimulation3D::get().ground();
    if (!ground.active()) return;

    const Eigen::Matrix3f rotation = Eigen::Quaternionf::FromTwoVectors(Vectorf<3>::UnitY(), ground.normal()).toRotationMatrix();
    const auto corner = [&](float pX, float pZ)
    {
        const Vectorf<3> position = ground.normal() * ground.height() + rotation * Vectorf<3>(pX, 0.0f, pZ);
        return glm::vec3(position.x(), position.y(), position.z());
    };

    const int lineCount = 20; // on each side of the middle
    const float distance = 0.1f;
    const float size = lineCount * distance;
    ofSetColor(mColor);
    for (int i = -lineCount; i <= lineCount; ++i)
    {
        ofDrawLine(corner(i * distance, -size), corner(i * distance, size));
        ofDrawLine(corner(-size, i * distance), corner(size, i * distance));
    }
}
