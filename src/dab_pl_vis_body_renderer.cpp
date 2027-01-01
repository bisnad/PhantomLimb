/** \file dab_pl_vis_body_renderer.cpp
*/

#include "dab_pl_vis_body_renderer.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

bool
BodyRenderer::setup()
{
    bool success = mSegmentShader.load("shaders/body.vert", "shaders/body_segment.frag");
    success = mWingShader.load("shaders/body.vert", "shaders/body_wing.frag") && success;

    // OpenGL 3.2 doesn't support wide lines (on macOS, all lines are one pixel wide), so the geometry
    // shader turns them into rectangles
    success = mSegmentLineShader.load("shaders/body.vert", "shaders/body_segment.frag", "shaders/body_line.geom") && success;
    success = mWingLineShader.load("shaders/body.vert", "shaders/body_wing.frag", "shaders/body_line.geom") && success;

    success = mDepthShader.load("shaders/body.vert", "shaders/body_depth.frag") && success;
    success = mDepthLineShader.load("shaders/body.vert", "shaders/body_depth.frag", "shaders/body_line.geom") && success;

    success = mSegmentImages.add("textures/segmentTexture_2_1.jpg") && success;
    success = mWingImages.add("textures/wingTexture_2_1.jpg") && success;

    return success;
}

void
BodyRenderer::applySettings(const RenderSettings& pSettings)
{
    mSegmentLineWidth = pSettings.mSegmentLineWidth;
    mWingLineWidth = pSettings.mWingLineWidth;
    mSegmentImages.applySettings(pSettings.mSegmentImages);
    mWingImages.applySettings(pSettings.mWingImages);
    mLight = pSettings.mLight;
}

void
BodyRenderer::gatherSettings(RenderSettings& pSettings) const
{
    pSettings.mSegmentLineWidth = mSegmentLineWidth;
    pSettings.mWingLineWidth = mWingLineWidth;
    pSettings.mSegmentImages = mSegmentImages.settings();
    pSettings.mWingImages = mWingImages.settings();
    pSettings.mLight = mLight;
}

template<typename ObjectList>
void
BodyRenderer::updateItems(const ObjectList& pObjects, DrawItems& pItems, std::vector<DrawItem*>& pOrder)
{
    for (auto& item : pItems) item.second.mUsed = false;
    pOrder.clear();
    std::vector<float> texCoords;

    for (const auto& object : pObjects)
    {
        const GridMesh& mesh = object->mesh();
        if (mesh.empty()) continue;

        // a new object can have the address of a deleted one, but its mesh has another version
        DrawItem& item = pItems[object.get()];
        item.mUsed = true;

        const int vertexCount = static_cast<int>(mesh.positions().size());
        item.mVbo.setVertexData(mesh.positions().data()->data(), 3, vertexCount, GL_STREAM_DRAW);
        item.mVbo.setNormalData(mesh.normals().data()->data(), vertexCount, GL_STREAM_DRAW);

        // the third value is the distance from the stripes. It is always there, because the VBO keeps the number of values
        const std::vector<float>& stripeDistances = object->stripeDistances();
        item.mStriped = !stripeDistances.empty();
        texCoords.clear();
        for (int vI = 0; vI < vertexCount; ++vI)
        {
            const Vectorf<2>& texCoord = mesh.texCoords()[vI];
            texCoords.insert(texCoords.end(), { texCoord.x(), texCoord.y(), item.mStriped ? stripeDistances[vI] : 1.0f });
        }
        item.mVbo.setAttributeData(ofShader::TEXCOORD_ATTRIBUTE, texCoords.data(), 3, vertexCount, GL_STREAM_DRAW);

        if (item.mVersion != mesh.version())
        {
            item.mVbo.setIndexData(mesh.indices().data(), static_cast<int>(mesh.indices().size()), GL_STATIC_DRAW);
            item.mVersion = mesh.version();
        }

        item.mStyle = object->style();
        item.mSurface = object->surface();
        item.mLongLines = object->longLines();
        item.mCrossLines = object->crossLines();

        pOrder.push_back(&item);
    }

    for (auto item = pItems.begin(); item != pItems.end();)
    {
        if (item->second.mUsed) ++item;
        else item = pItems.erase(item);
    }
}

void
BodyRenderer::update(const BodyVisualization& pVisualization)
{
    updateItems(pVisualization.visualBodySegments(), mSegmentItems, mSegmentOrder);
    updateItems(pVisualization.visualBodyWings(), mWingItems, mWingOrder);
}

void
BodyRenderer::renderSurface(Output pOutput)
{
    render(&DrawItem::mSurface, GL_TRIANGLES, 1.0f, pOutput);
}

void
BodyRenderer::renderLongWire(float pLineWidthScale, Output pOutput)
{
    render(&DrawItem::mLongLines, GL_LINES, pLineWidthScale, pOutput);
}

void
BodyRenderer::renderTransWire(float pLineWidthScale, Output pOutput)
{
    render(&DrawItem::mCrossLines, GL_LINES, pLineWidthScale, pOutput);
}

void
BodyRenderer::render(IndexRange DrawItem::* pRange, int pDrawMode, float pLineWidthScale, Output pOutput)
{
    const bool lines = pDrawMode == GL_LINES;

    const ofShader* wingShader = lines ? &mWingLineShader : &mWingShader;
    const ofShader* segmentShader = lines ? &mSegmentLineShader : &mSegmentShader;
    if (pOutput == Output::Depth) wingShader = segmentShader = lines ? &mDepthLineShader : &mDepthShader;

    render(mWingOrder, *wingShader, mWingImages, pRange, pDrawMode, mWingLineWidth * pLineWidthScale);
    render(mSegmentOrder, *segmentShader, mSegmentImages, pRange, pDrawMode, mSegmentLineWidth * pLineWidthScale);
}

void
BodyRenderer::render(const std::vector<DrawItem*>& pItems, const ofShader& pShader, const ImageList& pImages, IndexRange DrawItem::* pRange, int pDrawMode, float pLineWidth)
{
    if (pItems.empty() || !pShader.isLoaded()) return;

    pShader.begin();

    pShader.setUniform3f("lightPosition", mLight.mPosition.x(), mLight.mPosition.y(), mLight.mPosition.z());
    pShader.setUniform1f("diffuseLightScale", mLight.mDiffuseScale);
    pShader.setUniform1f("ambientLightScale", mLight.mAmbientScale);
    pShader.setUniform1f("specularLightScale", mLight.mSpecularScale);
    pShader.setUniform1f("specularLightPow", mLight.mSpecularPow);

    if (pDrawMode == GL_LINES)
    {
        const ofRectangle viewport = ofGetNativeViewport();
        pShader.setUniform2f("viewportSize", viewport.width, viewport.height);
        pShader.setUniform1f("lineWidth", std::max(pLineWidth, 1.0f));
    }

    const ofTexture* texture = pImages.selected();
    if (texture != nullptr) pShader.setUniformTexture("textureMap", *texture, 1);

    for (const DrawItem* item : pItems)
    {
        const IndexRange range = item->*pRange;
        if (range.mCount == 0) continue;

        const std::array<float, 4>& color = item->mStyle.mColor;
        pShader.setUniform4f("color", color[0], color[1], color[2], color[3]);
        pShader.setUniform1f("textureColorScale", texture != nullptr ? item->mStyle.mTextureColorScale : 0.0f);
        pShader.setUniform1f("textureAlphaScale", texture != nullptr ? item->mStyle.mTextureAlphaScale : 0.0f);
        pShader.setUniform1f("stripeScale", item->mStriped ? item->mStyle.mTwistStripeScale : 0.0f);

        item->mVbo.drawElements(pDrawMode, range.mCount, range.mStart);
    }

    pShader.end();
}
