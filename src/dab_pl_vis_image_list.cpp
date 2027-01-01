/** \file dab_pl_vis_image_list.cpp
*/

#include "dab_pl_vis_image_list.h"

using namespace dab;
using namespace dab::pl;

bool
ImageList::add(const std::string& pFileName)
{
    ofPixels pixels;
    if (!ofLoadImage(pixels, pFileName))
    {
        ofLogError("ImageList") << "couldn't load " << pFileName;
        return false;
    }

    // a normal texture instead of a rectangle texture, so that it can be repeated
    ofTexture texture;
    texture.allocate(pixels, false);
    texture.setTextureWrap(GL_REPEAT, GL_REPEAT);

    mFileNames.push_back(pFileName);
    mTextures.push_back(texture);
    if (mSelectedIndex < 0) mSelectedIndex = 0;

    return true;
}

void
ImageList::clear()
{
    mFileNames.clear();
    mTextures.clear();
    mSelectedIndex = -1;
}

void
ImageList::select(int pIndex)
{
    if (pIndex >= 0 && pIndex < size()) mSelectedIndex = pIndex;
}

const ofTexture*
ImageList::selected() const
{
    return mSelectedIndex >= 0 ? &mTextures[mSelectedIndex] : nullptr;
}
