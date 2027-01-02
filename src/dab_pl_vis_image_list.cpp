/** \file dab_pl_vis_image_list.cpp
*/

#include "dab_pl_vis_image_list.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sFolder = "textures/";

} // namespace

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

void
ImageList::applySettings(const ImageSettings& pSettings)
{
    ImageList images;

    for (size_t iI = 0; iI < pSettings.mFileNames.size(); ++iI)
    {
        const std::string fileName = sFolder + pSettings.mFileNames[iI];
        const bool selected = static_cast<int>(iI) == pSettings.mSelectedIndex;

        // settings are applied for each changed value, so images that are already loaded are not read again
        const auto loaded = std::find(mFileNames.begin(), mFileNames.end(), fileName);
        if (loaded != mFileNames.end())
        {
            images.mFileNames.push_back(fileName);
            images.mTextures.push_back(mTextures[loaded - mFileNames.begin()]);
            if (images.mSelectedIndex < 0 || selected) images.mSelectedIndex = images.size() - 1;
            continue;
        }

        if (!ofFile::doesFileExist(fileName))
        {
            ofLogNotice("ImageList") << fileName << " is missing";
            continue;
        }
        if (images.add(fileName) && selected) images.select(images.size() - 1);
    }

    if (images.size() > 0) *this = images;
}

ImageSettings
ImageList::settings() const
{
    ImageSettings settings;
    for (const std::string& fileName : mFileNames) settings.mFileNames.push_back(fileName.compare(0, sFolder.size(), sFolder) == 0 ? fileName.substr(sFolder.size()) : fileName);
    settings.mSelectedIndex = mSelectedIndex;
    return settings;
}

const ofTexture*
ImageList::selected() const
{
    return mSelectedIndex >= 0 ? &mTextures[mSelectedIndex] : nullptr;
}
