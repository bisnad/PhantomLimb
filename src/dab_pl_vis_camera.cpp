/** \file dab_pl_vis_camera.cpp
*/

#include "dab_pl_vis_camera.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_scene.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

void
Camera::setup()
{
    setNearClip(0.01f);
    setFarClip(100.0f);
    showDefault();
}

void
Camera::showDefault()
{
    setFov(60.0f);
    setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
    setPosition(0.0f, 0.65f, 0.85f);
    lookAt(glm::vec3(0.0f, 0.05f, 0.0f));
}

void
Camera::showFront(float pDistance)
{
    setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
    setPosition(0.0f, 0.0f, pDistance);
    lookAt(glm::vec3(0.0f, 0.0f, 0.0f));
}

void
Camera::showScene(const Scene& pScene)
{
    const SceneSettings::View* view = pScene.view();
    if (view == nullptr)
    {
        showStage();
        return;
    }

    const glm::vec3 target(view->mTarget.x(), view->mTarget.y(), view->mTarget.z());
    setFov(view->mFieldOfView);
    setTarget(target);
    setPosition(view->mPosition.x(), view->mPosition.y(), view->mPosition.z());
    lookAt(target, glm::vec3(0.0f, 1.0f, 0.0f));
    if (!view->mFollow.empty()) mFollowedPosition = Creature(view->mFollow).center();
}

void
Camera::showStage()
{
    // the whole stage is visible in windows of any shape
    const glm::vec3 center(0.5f * Scene::width(), 0.5f * Scene::height(), 0.0f);
    const float aspect = static_cast<float>(ofGetWidth()) / std::max(1, ofGetHeight());
    const float height = std::max(Scene::height(), Scene::width() / aspect);
    setFov(2.0f); // from far away, so that it looks flat, as in the original software
    const float distance = 0.5f * height / std::tan(0.5f * ofDegToRad(getFov()));
    setTarget(center);
    // the original view: x points to the right and y downwards
    setPosition(center - glm::vec3(0.0f, 0.0f, distance));
    lookAt(center, glm::vec3(0.0f, -1.0f, 0.0f));
}

void
Camera::follow(const Scene& pScene)
{
    if (pScene.view() == nullptr) return;
    const std::string& name = pScene.view()->mFollow;
    if (name.empty() || BodySimulation::get().bodySegment(name) == nullptr) return;

    const Vectorf<3> position = Creature(name).center();
    const glm::vec3 movement(position.x() - mFollowedPosition.x(), 0.0f, position.z() - mFollowedPosition.z());
    mFollowedPosition = position;
    // the camera controls the position itself while a mouse button is pressed
    if (!std::isfinite(glm::length(movement)) || ofGetMousePressed()) return;

    const glm::quat orientation = getOrientationQuat();
    setTarget(getTarget().getPosition() + movement);
    setPosition(getPosition() + movement);
    setOrientation(orientation);
}
