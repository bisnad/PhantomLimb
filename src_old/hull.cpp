/** \file hull.cpp
*/

#include "hull.h"
#include <QVector>

using namespace iso;

Hull::Hull()
: mId(0)
, mActive(false)
{}

Hull::Hull(int pId)
: mId(pId)
, mActive(false)
{}

Hull::~Hull()
{}

void
Hull::update( const vis2::Arrayf& pHullData )
{
    std::cout << "Hull::update( const vis2::Arrayf& pHullData ) begin\n";
    
    mHullData = pHullData;
    int hullPointCount = mHullData.size() / 2;
    if( hullPointCount == 0 )
    {
        mActive = false;
        return;
    }
    else mActive = true;
    
    // sort points vertically
    vis2::Arrayf verticalPointIndices(hullPointCount);
    for(int i=0; i<hullPointCount; ++i) verticalPointIndices[i] = i;

    bool sorted = false;
    while( sorted != true )
    {
        sorted = true;
        
        for(int i=1; i<hullPointCount; ++i)
        {
            if( mHullData[ verticalPointIndices[i-1] * 2 + 1 ] > mHullData[ verticalPointIndices[i] * 2 + 1 ] )
            {
                int tmp = verticalPointIndices[i-1];
                verticalPointIndices[i-1] = verticalPointIndices[i];
                verticalPointIndices[i] = tmp;
                
                sorted = false;
            }
        }
    }
    
    // look for the centermost point among the highest three points
    int headPointIndex;
    if( hullPointCount == 1 ) headPointIndex = 0;
    else if( hullPointCount == 2 ) headPointIndex = verticalPointIndices[0];
    else
    {
        int point0X = mHullData[ verticalPointIndices[0] * 2 ];
        int point1X = mHullData[ verticalPointIndices[1] * 2 ];
        int point2X = mHullData[ verticalPointIndices[2] * 2 ];
        
        if( (point0X > point1X && point0X < point2X) || (point0X < point1X && point0X > point2X) ) headPointIndex = verticalPointIndices[0];
        else if( (point1X > point0X && point1X < point2X) || (point1X < point0X && point1X > point2X) ) headPointIndex = verticalPointIndices[1];
        else headPointIndex = verticalPointIndices[2];
    }
    
    // debug
    std::cout << "top points\n";
    for(int i=0; i<hullPointCount && i<3; ++i)
    {
        std::cout << "i " << i << " pI " << verticalPointIndices[i] << " pos " << mHullData[  verticalPointIndices[i] * 2 ] << " " << mHullData[  verticalPointIndices[i] * 2 + 1 ] << "\n";
        if( i == headPointIndex ) std::cout << " head\n";
        else std::cout << "non head\n";
    }
    
    std::cout << "Hull::update( const vis2::Arrayf& pHullData ) end\n";
}