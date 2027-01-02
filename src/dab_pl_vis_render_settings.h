/** \file dab_pl_vis_render_settings.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <array>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// How strongly the different images of the creatures are mixed. 0: not visible, larger than 1: brighter.
/// The sharp and the blurred images are drawn separately, so their lines can have different widths.
/// The default values are those of the original software.
struct GlowSettings
{
    float mSurfaceScale = 1.0f;
    float mLongWireScale = 0.0f;
    float mTransWireScale = 1.0f;
    float mLineWidthScale = 1.0f;

    float mBlurSurfaceScale = 1.0f;
    float mBlurLongWireScale = 0.0f;
    float mBlurTransWireScale = 1.0f;
    float mBlurLineWidthScale = 1.0f;

    /// Size of the glow, in pixels of the blurred images, which have half the resolution.
    int mBlurRadius = 1;
    int mBlurPasses = 1; ///< with two or more, the glow becomes larger, rounder and softer

    float mFinalScale = 1.0f; ///< brightness of the whole picture, including the background
};

/// Objects are sharp at the focal plane, which is parallel to the screen, and blurred in front of and
/// behind it. All distances have the unit of the scene, and start at the camera.
struct FocusSettings
{
    bool mEnabled = false;
    float mDistance = 1.0f; ///< from the camera to the focal plane
    float mRange = 0.1f; ///< thickness of the region around the focal plane that is completely sharp
    float mFalloff = 0.5f; ///< distance from this region at which the blur reaches its maximum
    float mMaxBlur = 12.0f; ///< radius in pixels
};

/// Values of the original software.
struct LightSettings
{
    Vectorf<3> mPosition = Vectorf<3>(1.0f, 1.0f, 0.0f); ///< relative to the camera
    float mDiffuseScale = 0.5f;
    float mAmbientScale = 0.2f;
    float mSpecularScale = 0.5f;
    float mSpecularPow = 20.0f; ///< with larger values, highlights are smaller
};

/// Names of image files, one of which is selected.
struct ImageSettings
{
    std::vector<std::string> mFileNames;
    int mSelectedIndex = -1;
};

/// Everything in a visualization file that doesn't belong to the BodyVisualization. To use the settings,
/// pass them to BodyRenderer::applySettings() and PostProcessing::applySettings().
struct RenderSettings
{
    GlowSettings mGlow;
    FocusSettings mFocus;
    std::array<float, 3> mBackground = { { 0.0f, 0.0f, 0.0f } };

    LightSettings mLight; ///< missing in older files, see VisualizationData
    bool mShowBoundaries = true; ///< whether the app should draw the lines of the boundaries
    bool mShowSkeletons = false; ///< whether the app should use a SkeletonRenderer

    float mSegmentLineWidth = 1.0f;
    float mWingLineWidth = 0.1f;
    ImageSettings mSegmentImages;
    ImageSettings mWingImages;

    /// Position and zoom of the two-dimensional view of the original software. The renderers don't use them.
    Vectorf<3> mViewScale = Vectorf<3>(1.0f, 1.0f, 1.0f);
    Vectorf<3> mViewTranslation = Vectorf<3>(0.0f, 0.0f, 0.0f);
};

} // namespace pl

} // namespace dab
