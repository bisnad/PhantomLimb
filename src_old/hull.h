/** \file hull.h
*/

#ifndef _hull_h_
#define _hull_h_

#include <iostream>
#include <iso_visual2/iso_vis_array.h>


namespace iso
{

class Hull
{
public:
    Hull();
    Hull(int pId);
    ~Hull();
    
    void update( const vis2::Arrayf& pHullData );
    
protected:
    int mId;
    bool mActive;
    
    vis2::Arrayf mHullData;
//    vis2::Vector3f mTopCenterPoint;
//    vis2::Vector3f mTopLeft
};

};


#endif
