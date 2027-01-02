/** \file dab_pl_vis_post_processing.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_vis_render_settings.h"

namespace dab
{

namespace pl
{

class BodyRenderer;

/// Draws the creatures with glow and depth of field.
///
/// The result is a texture, so it can also be sent to other software.
class PostProcessing
{
public:
    /// Parts of the creatures.
    enum LayerType { Surface, LongWire, TransWire, LayerCount };

    /// Loads the shaders. Needs an OpenGL context, so call it in ofApp::setup().
    bool setup(int pWidth, int pHeight);

    /// Does nothing if the size is the same.
    void resize(int pWidth, int pHeight);

    GlowSettings& glow() { return mGlow; }
    FocusSettings& focus() { return mFocus; }
    void setBackground(const ofFloatColor& pColor) { mBackground = pColor; }

    /// For simple controls such as keys. They replace all glow settings, including those of a file.
    void toggleLayer(LayerType pType);
    void toggleGlow();
    void changeLineWidth(float pChange); ///< 1 to 20 pixels

    void toggleFocus() { mFocus.mEnabled = !mFocus.mEnabled; }
    void changeFocusDistance(float pChange);
    void changeFocusBlur(float pChange);

    /// Glow, focus and background.
    void applySettings(const RenderSettings& pSettings);
    void gatherSettings(RenderSettings& pSettings) const;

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

    static void allocate(ofFbo& pFbo, int pWidth, int pHeight, int pFormat, int pFilter, int pSampleCount, bool pDepth);
    static void renderBodies(BodyRenderer& pRenderer, LayerType pType, float pLineWidthScale, bool pDepth);

    void renderLayer(ofFbo& pFbo, BodyRenderer& pRenderer, const ofCamera& pCamera, LayerType pType, float pLineWidthScale);
    void renderDepth(BodyRenderer& pRenderer, const ofCamera& pCamera);
    void blur(Layer& pLayer);
    void mix();
    void applyFocus();
    void fillScreen() const;

    void updateGlow(); ///< after a simple control was used

    float sharpScale(int pType) const;
    float blurScale(int pType) const;

    GlowSettings mGlow;
    FocusSettings mFocus;
    ofFloatColor mBackground = ofFloatColor(0.0f, 0.0f, 0.0f);

    // simple controls
    bool mLayerVisible[LayerCount] = { true, false, true };
    bool mGlowVisible = true;
    float mLineWidth = 1.0f;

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
