/** \file image_archive.cpp
*/

#include "image_archive.h"
#include <iso_visual2/iso_vis_file_tools.h>

using namespace iso;

ImageArchive::ImageArchive()
{
    
}

ImageArchive::~ImageArchive()
{
    mImages.clear();
    mImageFileNames.clear();
}

const QVector< base::String >&
ImageArchive::imageFileNames() const
{
    return mImageFileNames;
}

void
ImageArchive::addImage( const base::String& pImageFileName ) throw( vis2::VisException )
{    
    try
    {
        mImageFileNames.append(pImageFileName);
        
        vis2::TypedImage<unsigned char>* image = new vis2::TypedImage<unsigned char>( pImageFileName );
        vis2::FileTools().get().load( pImageFileName, *image );
        mImages.append( image );
    }
    catch (vis2::VisException& e)
    {
        throw;
    }
}

vis2::TypedImage<unsigned char>*
ImageArchive::retrieveImage( int pImageIndex ) throw( vis2::VisException )
{
    if( pImageIndex >= mImages.size() )  throw(vis2::VisException( "ERR_VIS", base::String("Image Index %1 exceeds number of images stored %2").arg(pImageIndex).arg(mImages.size()), __FILE__, __FUNCTION__, __LINE__ ));
    
    return mImages[pImageIndex];
}

void
ImageArchive::retrieveImage( int pImageIndex, vis2::TypedImage<unsigned char>* pImage ) throw( vis2::VisException )
{
    if( pImageIndex >= mImages.size() ) throw(vis2::VisException( "ERR_VIS", base::String("Image Index %1 exceeds number of images stored %2").arg(pImageIndex).arg(mImages.size()), __FILE__, __FUNCTION__, __LINE__ ));
    
    vis2::TypedImage<unsigned char>* archivedImage = mImages[pImageIndex];
    
    if( pImage->size() != archivedImage->size() ) throw(vis2::VisException( "ERR_VIS", base::String("supplied image size %1 doesn't match archived image size %2").arg(pImage->size()).arg(archivedImage->size()), __FILE__, __FUNCTION__, __LINE__ ));
    if( pImage->colorType() != archivedImage->colorType() ) throw(vis2::VisException( "ERR_VIS", base::String("supplied image colortype %1 doesn't match archived image colorType %2").arg(pImage->colorType()).arg(archivedImage->colorType()), __FILE__, __FUNCTION__, __LINE__ ));
    
    vis2::Buffer< unsigned char >* archivedBuffer = archivedImage->buffer();
    vis2::Buffer< unsigned char >* submittedBuffer = pImage->buffer();
    
    int valueCount = archivedBuffer->mTotalValueCount;
    
    memcpy( submittedBuffer->m, archivedBuffer->m, valueCount * sizeof(unsigned char) );
    pImage->setChanged();
    
    //pImage->reset( archivedImage->size(), archivedImage->colorType(), archivedImage->buffer() );
}

void
ImageArchive::reset()
{
    mImages.clear();
    mImageFileNames.clear();
}
