/** \file dab_pl_vis_image_list.h
*/

#pragma once

#include "ofMain.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Textures, one of which is selected.
class ImageList
{
public:
    /// Path relative to the data folder. Returns false, and adds nothing, if the image can't be loaded.
    /// The first image is selected automatically.
    bool add(const std::string& pFileName);
    void clear();

    int size() const { return static_cast<int>(mTextures.size()); }
    const std::vector<std::string>& fileNames() const { return mFileNames; }

    int selectedIndex() const { return mSelectedIndex; } ///< -1 if the list is empty
    void select(int pIndex); ///< does nothing if the index is invalid
    const ofTexture* selected() const; ///< nullptr if the list is empty

protected:
    std::vector<std::string> mFileNames;
    std::vector<ofTexture> mTextures;
    int mSelectedIndex = -1;
};

} // namespace pl

} // namespace dab
