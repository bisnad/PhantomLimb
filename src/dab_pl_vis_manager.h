/** \file dab_pl_vis_manager.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_body_renderer.h"
#include "dab_pl_vis_boundary_renderer.h"
#include "dab_pl_vis_camera.h"
#include "dab_pl_vis_ground_renderer.h"
#include "dab_pl_vis_post_processing.h"
#include "dab_pl_vis_render_settings.h"
#include "dab_pl_vis_skeleton_renderer.h"

namespace dab
{

namespace pl
{

/// Draws everything that is visible. As in the original software, boundaries are behind the creatures and skeletons in front of
/// them, and all of them are part of PostProcessing::texture(). What the creatures look like is calculated by BodyVisualization.
class VisualizationManager
{
public:
    /// Needs an OpenGL context, so call it in ofApp::setup(), before creatures are created. Parts that can't be drawn are
    /// written to the log.
    void setup(int pWidth, int pHeight);
    void resize(int pWidth, int pHeight);

    void update(); ///< call this after the simulation
    void draw();

    /// Everything that can be saved in a file, apart from the styles in BodyVisualization.
    RenderSettings gatherSettings() const;
    void applySettings(const RenderSettings& pSettings);

    Camera& camera() { return mCamera; }
    PostProcessing& postProcessing() { return mPostProcessing; }
    BoundaryRenderer& boundaryRenderer() { return mBoundaryRenderer; }
    SkeletonRenderer& skeletonRenderer() { return mSkeletonRenderer; }

protected:
    void drawAttractions() const;

    Camera mCamera;
    BodyRenderer mBodyRenderer;
    PostProcessing mPostProcessing;
    BoundaryRenderer mBoundaryRenderer;
    SkeletonRenderer mSkeletonRenderer;
    GroundRenderer mGroundRenderer;
};

} // namespace pl

} // namespace dab
