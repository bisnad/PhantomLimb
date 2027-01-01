/** \file dab_pl_vis_post_processing.h
*/

#pragma once

#include "ofMain.h"

namespace dab
{

namespace pl
{

class BodyRenderer;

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

/// Draws the creatures with glow and depth of field.
///
/// The result is a texture, so it can also be sent to other software.
class PostProcessing
{
public:
    /// Loads the shaders. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup(int pWidth, int pHeight);

    /// Does nothing if the size is the same.
    void resize(int pWidth, int pHeight);

    GlowSettings& glow() { return mGlow; }
    FocusSettings& focus() { return mFocus; }
    void setBackground(const ofFloatColor& pColor) { mBackground = pColor; }

    /// Draws the creatures into the texture. Call this after BodyRenderer::update().
    void render(BodyRenderer& pRenderer, const ofCamera& pCamera);

    const ofTexture& texture() const;
    void draw(float pX, float pY, float pWidth, float pHeight) const;

protected:
    /// One part of the creatures, such as the surface.
    struct Layer
    {
        ofFbo mSharp;
        ofFbo mSmall; ///< half resolution
        ofFbo mBlurred;
    };

    enum LayerType { Surface, LongWire, TransWire, LayerCount };

    static void allocate(ofFbo& pFbo, int pWidth, int pHeight, int pFormat, int pFilter, int pSampleCount, bool pDepth);
    static void renderBodies(BodyRenderer& pRenderer, LayerType pType, float pLineWidthScale, bool pDepth);

    void renderLayer(ofFbo& pFbo, BodyRenderer& pRenderer, const ofCamera& pCamera, LayerType pType, float pLineWidthScale);
    void renderDepth(BodyRenderer& pRenderer, const ofCamera& pCamera);
    void blur(Layer& pLayer);
    void mix();
    void applyFocus();
    void fillScreen() const;

    float sharpScale(int pType) const;
    float blurScale(int pType) const;

    GlowSettings mGlow;
    FocusSettings mFocus;
    ofFloatColor mBackground = ofFloatColor(0.0f, 0.0f, 0.0f);

    int mWidth = 0;
    int mHeight = 0;
    bool mReady = false;

    Layer mLayers[LayerCount];
    ofFbo mBlurBuffer;
    ofFbo mMixed;
    ofFbo mDepth;
    ofFbo mFocused;
    bool mFocusApplied = false;

    ofShader mBlurShader;
    ofShader mMixShader;
    ofShader mFocusShader;
    ofVbo mScreen;
};

} // namespace pl

} // namespace dab
