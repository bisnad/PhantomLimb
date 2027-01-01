/** \file image_archive.h
*/

#ifndef _image_archive_h_
#define _image_archive_h_

#include <iostream>
#include <iso_visual2/iso_vis_image.h>

namespace iso
{

class ImageArchive
{
public:
    ImageArchive();
    ~ImageArchive();
    
    const QVector< base::String >& imageFileNames() const;
    
    void addImage( const base::String& pImageFileName ) throw( vis2::VisException );
    vis2::TypedImage<unsigned char>* retrieveImage( int pImageIndex ) throw( vis2::VisException );
    void retrieveImage( int pImageIndex, vis2::TypedImage<unsigned char>* pImage ) throw( vis2::VisException );
    
    void reset();
    
protected:
    QVector< base::String > mImageFileNames;
    QVector< vis2::TypedImage<unsigned char>* > mImages;
    
};
    
};

#endif
