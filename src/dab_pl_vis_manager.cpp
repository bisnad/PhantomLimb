/** \file dab_pl_vis_manager.cpp
*/

#include "dab_pl_vis_manager.h"
#include "dab_pl_scene_manager.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_vis_body_visualization.h"

using namespace dab;
using namespace dab::pl;

void
VisualizationManager::setup(int pWidth, int pHeight)
{
    const std::string name = "VisualizationManager";
    if (!mBodyRenderer.setup()) ofLogError(name) << "shaders or textures are missing in " << ofToDataPath("", true);
    if (!mBoundaryRenderer.setup()) ofLogError(name) << "boundaries can't be drawn";
    if (!mSkeletonRenderer.setup()) ofLogError(name) << "skeletons can't be drawn";
    if (!mGroundRenderer.setup()) ofLogError(name) << "the ground can't be drawn";
    if (!mPostProcessing.setup(pWidth, pHeight)) ofLogError(name) << "the glow and focus effects are not available";
    mPostProcessing.focus().mDistance = 0.9f;
    mPostProcessing.focus().mFalloff = 0.4f;
    mCamera.setup();

    // the look of new creatures
    BodyVisualization& visualization = BodyVisualization::get();
    visualization.defaultSegmentStyle().mColor = { { 0.6f, 0.85f, 1.0f, 1.0f } };
    visualization.defaultSegmentStyle().mTextureScale = Vectorf<2>(0.05f, 1.0f / 6.0f);
    visualization.defaultSegmentStyle().mTextureAlphaScale = 0.0f;
    visualization.defaultWingStyle().mColor = { { 0.3f, 0.5f, 1.0f, 0.5f } };
    visualization.defaultWingStyle().mTextureAlphaScale = 0.0f;
    visualization.defaultWingStyle().mTextureScale = Vectorf<2>(1.0f / 8.0f, 1.0f / 64.0f);
    visualization.setTextureVisible(false);
    visualization.setDefaultRegionColor({ { 0.3f, 0.0f, 0.3f, 0.5f } });
}

void
VisualizationManager::resize(int pWidth, int pHeight)
{
    mPostProcessing.resize(pWidth, pHeight);
}

void
VisualizationManager::update()
{
    const Scene* scene = SceneManager::get().scene();
    if (scene != nullptr) mCamera.follow(*scene);

    BodyVisualization::get().update();
    mBodyRenderer.update(BodyVisualization::get());
}

void
VisualizationManager::draw()
{
    // without this, the camera doesn't react to the mouse
    mCamera.begin();
    mCamera.end();

    const auto drawBehind = [this](BodyRenderer::Output pOutput)
    {
        mBoundaryRenderer.renderRegions(BodyVisualization::get(), pOutput);
        mGroundRenderer.render(pOutput);
        mBoundaryRenderer.renderLines(BodyVisualization::get(), pOutput);
    };
    const auto drawInFront = [this](BodyRenderer::Output pOutput) { mSkeletonRenderer.render(BodySimulation::get(), pOutput); };
    mPostProcessing.render(mBodyRenderer, mCamera, drawBehind, drawInFront);
    mPostProcessing.draw(0.0f, 0.0f, ofGetWidth(), ofGetHeight());

    // only a help for the keyboard control, so it isn't part of the texture
    mCamera.begin();
    drawAttractions();
    mCamera.end();
}

void
VisualizationManager::drawAttractions() const
{
    ofSetColor(255, 128, 0);
    for (const PointAttraction* attraction : BodySimulation::get().pointAttractions())
    {
        const Vectorf<3>& position = attraction->position();
        ofDrawSphere(position.x(), position.y(), position.z(), 0.008f);
    }
}

RenderSettings
VisualizationManager::gatherSettings() const
{
    RenderSettings settings;
    mBodyRenderer.gatherSettings(settings);
    mPostProcessing.gatherSettings(settings);
    settings.mShowSkeletons = mSkeletonRenderer.visible();
    settings.mShowBoundaries = mBoundaryRenderer.linesVisible();
    return settings;
}

void
VisualizationManager::applySettings(const RenderSettings& pSettings)
{
    mBodyRenderer.applySettings(pSettings);
    mPostProcessing.applySettings(pSettings);
    mSkeletonRenderer.setVisible(pSettings.mShowSkeletons);
    mBoundaryRenderer.setLinesVisible(pSettings.mShowBoundaries);
}
