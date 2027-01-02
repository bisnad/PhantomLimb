/** \file dab_pl_vis_post_processing.cpp
*/

#include "dab_pl_vis_post_processing.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Depth of the background. Must be the same as in focus.frag.
const float sBackgroundDepth = 1.0e6f;

} // namespace

bool
PostProcessing::setup(int pWidth, int pHeight)
{
    mReady = mBlurShader.load("shaders/screen.vert", "shaders/blur.frag");
    mReady = mMixShader.load("shaders/screen.vert", "shaders/mix.frag") && mReady;
    mReady = mFocusShader.load("shaders/screen.vert", "shaders/focus.frag") && mReady;

    // one triangle that is larger than the screen
    const glm::vec3 vertices[3] = { { -1.0f, -1.0f, 0.0f }, { 3.0f, -1.0f, 0.0f }, { -1.0f, 3.0f, 0.0f } };
    mScreen.setVertexData(vertices, 3, GL_STATIC_DRAW);

    resize(pWidth, pHeight);
    updateGlow();

    return mReady;
}

void
PostProcessing::allocate(ofFbo& pFbo, int pWidth, int pHeight, int pFormat, int pFilter, int pSampleCount, bool pDepth)
{
    ofFboSettings settings;
    settings.width = pWidth;
    settings.height = pHeight;
    settings.internalformat = pFormat;
    settings.textureTarget = GL_TEXTURE_2D;
    settings.minFilter = pFilter;
    settings.maxFilter = pFilter;
    settings.wrapModeHorizontal = GL_CLAMP_TO_EDGE;
    settings.wrapModeVertical = GL_CLAMP_TO_EDGE;
    settings.numSamples = pSampleCount;
    settings.useDepth = pDepth;
    pFbo.allocate(settings);
}

void
PostProcessing::resize(int pWidth, int pHeight)
{
    // the size is zero when the window is minimized
    if (pWidth < 1 || pHeight < 1 || (pWidth == mWidth && pHeight == mHeight)) return;

    mWidth = pWidth;
    mHeight = pHeight;
    const int smallWidth = std::max(mWidth / 2, 1);
    const int smallHeight = std::max(mHeight / 2, 1);

    for (Layer& layer : mLayers)
    {
        allocate(layer.mSharp, mWidth, mHeight, GL_RGBA8, GL_LINEAR, 4, false);
        allocate(layer.mSmall, smallWidth, smallHeight, GL_RGBA8, GL_LINEAR, 4, false);
        allocate(layer.mBlurred, smallWidth, smallHeight, GL_RGBA16F, GL_LINEAR, 0, false);
    }

    allocate(mBehind, mWidth, mHeight, GL_RGBA8, GL_LINEAR, 4, false);
    allocate(mInFront, mWidth, mHeight, GL_RGBA8, GL_LINEAR, 4, false);
    allocate(mBlurBuffer, smallWidth, smallHeight, GL_RGBA16F, GL_LINEAR, 0, false);
    allocate(mMixed, mWidth, mHeight, GL_RGBA8, GL_LINEAR, 0, false);
    allocate(mDepth, mWidth, mHeight, GL_R32F, GL_NEAREST, 0, true);
    allocate(mFocused, mWidth, mHeight, GL_RGBA8, GL_LINEAR, 0, false);
}

void
PostProcessing::toggleLayer(LayerType pType)
{
    mLayerVisible[pType] = !mLayerVisible[pType];
    updateGlow();
}

void
PostProcessing::toggleGlow()
{
    mGlowVisible = !mGlowVisible;
    updateGlow();
}

void
PostProcessing::changeLineWidth(float pChange)
{
    mLineWidth = std::min(std::max(mLineWidth + pChange, 1.0f), 20.0f);
    updateGlow();
}

void
PostProcessing::changeFocusDistance(float pChange)
{
    mFocus.mDistance = std::max(mFocus.mDistance + pChange, 0.05f);
}

void
PostProcessing::changeFocusBlur(float pChange)
{
    mFocus.mMaxBlur = std::min(std::max(mFocus.mMaxBlur + pChange, 0.0f), 40.0f);
}

void
PostProcessing::updateGlow()
{
    mGlow.mSurfaceScale = mLayerVisible[Surface] ? 1.2f : 0.0f;
    mGlow.mLongWireScale = mLayerVisible[LongWire] ? 1.0f : 0.0f;
    mGlow.mTransWireScale = mLayerVisible[TransWire] ? 1.0f : 0.0f;
    mGlow.mLineWidthScale = mLineWidth;

    const float glowScale = mGlowVisible ? 1.5f : 0.0f;
    mGlow.mBlurSurfaceScale = mGlow.mSurfaceScale * glowScale;
    mGlow.mBlurLongWireScale = mGlow.mLongWireScale * glowScale;
    mGlow.mBlurTransWireScale = mGlow.mTransWireScale * glowScale;
    mGlow.mBlurLineWidthScale = mLineWidth * 2.0f;
    mGlow.mBlurRadius = 6;
    mGlow.mBlurPasses = 2;
}

void
PostProcessing::applySettings(const RenderSettings& pSettings)
{
    mGlow = pSettings.mGlow;
    mFocus = pSettings.mFocus;
    mBackground.set(pSettings.mBackground[0], pSettings.mBackground[1], pSettings.mBackground[2]);
}

void
PostProcessing::gatherSettings(RenderSettings& pSettings) const
{
    pSettings.mGlow = mGlow;
    pSettings.mFocus = mFocus;
    pSettings.mBackground = { { mBackground.r, mBackground.g, mBackground.b } };
}

float
PostProcessing::sharpScale(int pType) const
{
    if (pType == Surface) return mGlow.mSurfaceScale;
    return pType == LongWire ? mGlow.mLongWireScale : mGlow.mTransWireScale;
}

float
PostProcessing::blurScale(int pType) const
{
    if (pType == Surface) return mGlow.mBlurSurfaceScale;
    return pType == LongWire ? mGlow.mBlurLongWireScale : mGlow.mBlurTransWireScale;
}

void
PostProcessing::render(BodyRenderer& pRenderer, const ofCamera& pCamera, const DrawFunction& pDrawBehind, const DrawFunction& pDrawInFront)
{
    if (!mReady || mWidth == 0) return;

    const bool depthTest = glIsEnabled(GL_DEPTH_TEST) == GL_TRUE;
    ofPushStyle();
    ofDisableDepthTest();

    // like the original, without depth test. Images that are not visible are left out.
    ofEnableBlendMode(OF_BLENDMODE_ALPHA);
    for (int type = 0; type < LayerCount; ++type)
    {
        if (sharpScale(type) != 0.0f) renderLayer(mLayers[type].mSharp, pRenderer, pCamera, static_cast<LayerType>(type), mGlow.mLineWidthScale);
        if (blurScale(type) != 0.0f) renderLayer(mLayers[type].mSmall, pRenderer, pCamera, static_cast<LayerType>(type), mGlow.mBlurLineWidthScale);
    }

    renderOther(mBehind, pCamera, mBackground, pDrawBehind);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA); // so that the opacity is also correct
    renderOther(mInFront, pCamera, ofFloatColor(0.0f, 0.0f, 0.0f, 0.0f), pDrawInFront);

    ofDisableBlendMode();
    for (int type = 0; type < LayerCount; ++type)
    {
        if (blurScale(type) != 0.0f) blur(mLayers[type]);
    }
    mix();

    mFocusApplied = mFocus.mEnabled && mFocus.mMaxBlur > 0.0f;
    if (mFocusApplied)
    {
        ofEnableDepthTest();
        renderDepth(pRenderer, pCamera, pDrawBehind, pDrawInFront);
        ofDisableDepthTest();
        applyFocus();
    }

    ofPopStyle();
    if (depthTest) ofEnableDepthTest();
}

void
PostProcessing::renderBodies(BodyRenderer& pRenderer, LayerType pType, float pLineWidthScale, bool pDepth)
{
    const BodyRenderer::Output output = pDepth ? BodyRenderer::Output::Depth : BodyRenderer::Output::Color;

    if (pType == Surface) pRenderer.renderSurface(output);
    else if (pType == LongWire) pRenderer.renderLongWire(pLineWidthScale, output);
    else pRenderer.renderTransWire(pLineWidthScale, output);
}

void
PostProcessing::renderLayer(ofFbo& pFbo, BodyRenderer& pRenderer, const ofCamera& pCamera, LayerType pType, float pLineWidthScale)
{
    pFbo.begin();
    // transparent, but with the color of the background, so that edges don't become darker or brighter
    ofClear(ofFloatColor(mBackground.r, mBackground.g, mBackground.b, 0.0f));

    // not pCamera.begin(), because an ofEasyCam would use the size of the image for the mouse control
    const ofRectangle viewport(0.0f, 0.0f, pFbo.getWidth(), pFbo.getHeight());
    ofGetCurrentRenderer()->bind(pCamera, viewport);
    renderBodies(pRenderer, pType, pLineWidthScale, false);
    ofGetCurrentRenderer()->unbind(pCamera);
    pFbo.end();

    // Calculates the smooth edges. Otherwise, this happens while another image is active, which causes an
    // OpenGL error in openFrameworks.
    pFbo.getTexture();
}

void
PostProcessing::renderOther(ofFbo& pFbo, const ofCamera& pCamera, const ofFloatColor& pClearColor, const DrawFunction& pDraw)
{
    pFbo.begin();
    ofClear(pClearColor);
    if (pDraw)
    {
        ofGetCurrentRenderer()->bind(pCamera, ofRectangle(0.0f, 0.0f, pFbo.getWidth(), pFbo.getHeight()));
        pDraw(BodyRenderer::Output::Color);
        ofGetCurrentRenderer()->unbind(pCamera);
    }
    pFbo.end();
    pFbo.getTexture(); // see renderLayer()
}

void
PostProcessing::renderDepth(BodyRenderer& pRenderer, const ofCamera& pCamera, const DrawFunction& pDrawBehind, const DrawFunction& pDrawInFront)
{
    mDepth.begin();
    const float background[4] = { sBackgroundDepth, 0.0f, 0.0f, 0.0f };
    const float farPlane = 1.0f;
    glClearBufferfv(GL_COLOR, 0, background);
    glClearBufferfv(GL_DEPTH, 0, &farPlane);

    ofGetCurrentRenderer()->bind(pCamera, ofRectangle(0.0f, 0.0f, mWidth, mHeight));
    for (int type = 0; type < LayerCount; ++type)
    {
        if (sharpScale(type) != 0.0f || blurScale(type) != 0.0f) renderBodies(pRenderer, static_cast<LayerType>(type), mGlow.mLineWidthScale, true);
    }
    if (pDrawBehind) pDrawBehind(BodyRenderer::Output::Depth);
    if (pDrawInFront) pDrawInFront(BodyRenderer::Output::Depth);
    ofGetCurrentRenderer()->unbind(pCamera);
    mDepth.end();
}

void
PostProcessing::fillScreen() const
{
    mScreen.draw(GL_TRIANGLES, 0, 3);
}

void
PostProcessing::blur(Layer& pLayer)
{
    // the blur is the mean of a square, which can be calculated first along x and then along y
    auto pass = [this](const ofFbo& pSource, ofFbo& pTarget, float pX, float pY)
    {
        pTarget.begin();
        mBlurShader.begin();
        mBlurShader.setUniformTexture("image", pSource.getTexture(), 1);
        mBlurShader.setUniform2f("stepSize", pX / pSource.getWidth(), pY / pSource.getHeight());
        mBlurShader.setUniform1i("radius", std::max(mGlow.mBlurRadius, 0));
        fillScreen();
        mBlurShader.end();
        pTarget.end();
    };

    for (int pI = 0; pI < std::max(mGlow.mBlurPasses, 1); ++pI)
    {
        pass(pI == 0 ? pLayer.mSmall : pLayer.mBlurred, mBlurBuffer, 1.0f, 0.0f);
        pass(mBlurBuffer, pLayer.mBlurred, 0.0f, 1.0f);
    }
}

void
PostProcessing::mix()
{
    static const std::string names[LayerCount] = { "surface", "longWire", "transWire" };

    mMixed.begin();
    mMixShader.begin();
    for (int type = 0; type < LayerCount; ++type)
    {
        mMixShader.setUniformTexture(names[type] + "Image", mLayers[type].mSharp.getTexture(), 2 * type + 1);
        mMixShader.setUniformTexture(names[type] + "BlurImage", mLayers[type].mBlurred.getTexture(), 2 * type + 2);
        mMixShader.setUniform1f(names[type] + "Scale", sharpScale(type));
        mMixShader.setUniform1f(names[type] + "BlurScale", blurScale(type));
    }
    mMixShader.setUniformTexture("behindImage", mBehind.getTexture(), 2 * LayerCount + 1);
    mMixShader.setUniformTexture("inFrontImage", mInFront.getTexture(), 2 * LayerCount + 2);
    mMixShader.setUniform1f("finalScale", mGlow.mFinalScale);
    fillScreen();
    mMixShader.end();
    mMixed.end();
}

void
PostProcessing::applyFocus()
{
    mFocused.begin();
    mFocusShader.begin();
    mFocusShader.setUniformTexture("image", mMixed.getTexture(), 1);
    mFocusShader.setUniformTexture("depthImage", mDepth.getTexture(), 2);
    mFocusShader.setUniform1f("focusDistance", mFocus.mDistance);
    mFocusShader.setUniform1f("focusRange", std::max(mFocus.mRange, 0.0f));
    mFocusShader.setUniform1f("falloff", std::max(mFocus.mFalloff, 1.0e-6f));
    mFocusShader.setUniform1f("maxBlur", mFocus.mMaxBlur);
    fillScreen();
    mFocusShader.end();
    mFocused.end();
}

const ofTexture&
PostProcessing::texture() const
{
    return mFocusApplied ? mFocused.getTexture() : mMixed.getTexture();
}

void
PostProcessing::draw(float pX, float pY, float pWidth, float pHeight) const
{
    if (!mReady || mWidth == 0) return;

    ofPushStyle();
    ofDisableBlendMode();
    ofSetColor(255);
    texture().draw(pX, pY, pWidth, pHeight);
    ofPopStyle();
}
