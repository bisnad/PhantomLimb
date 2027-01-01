/** boundary.cpp
//
//  Plant
//
//  Created by Daniel Bisig on 4/24/14.
//
*/

#include "boundary.h"
#include <iso_visual2/iso_vis_geom_tools.h>

using namespace iso;

double Boundary::sDouble2IntScale = 1000.0;

Boundary::Boundary( const base::String& pName, const vis2::Arrayf& pVertices, const vis2::Vector2f& pDepth, bool pOuterBoundary, float pRepulsionDistance, float pRepulsionAmount )
: mName( pName )
, mActive( true )
, mCollisionActive(true)
, mRepulsionActive(false)
, mWrapActive(false)
, mVertices( pVertices )
, mDepth( pDepth )
, mWrapBox(2)
, mOuterBoundary(pOuterBoundary)
, mRepulsionDistance(pRepulsionDistance)
, mRepulsionAmount(pRepulsionAmount)
{
    setupCollisionContour( mVertices );
    if( mRepulsionDistance > 0.0 ) setupRepulsionContour();
}

Boundary::Boundary( const Boundary& pBoundary )
: mName( pBoundary.mName )
, mActive( pBoundary.mActive )
, mCollisionActive( pBoundary.mCollisionActive )
, mRepulsionActive( pBoundary.mRepulsionActive )
, mWrapActive( pBoundary.mWrapActive )
, mVertices( pBoundary.mVertices )
, mDepth( pBoundary.mDepth )
, mCollisionContour( pBoundary.mCollisionContour )
, mRepulsionContour( pBoundary.mRepulsionContour )
, mWrapBox( pBoundary.mWrapBox )
, mOuterBoundary( pBoundary.mOuterBoundary)
, mRepulsionDistance( pBoundary.mRepulsionDistance)
, mRepulsionAmount( pBoundary.mRepulsionAmount)
, mCollisionPath( pBoundary.mCollisionPath )
, mRepulsionPath( pBoundary.mRepulsionPath )
{}

Boundary::~Boundary()
{}

const Boundary&
Boundary::operator=( const Boundary& pBoundary )
{
    mName = pBoundary.mName;
    mActive = pBoundary.mActive;
    mCollisionActive = pBoundary.mCollisionActive;
    mRepulsionActive = pBoundary.mRepulsionActive;
    mWrapActive = pBoundary.mWrapActive;
    mVertices = pBoundary.mVertices;
    mDepth = pBoundary.mDepth;
    mCollisionContour = pBoundary.mCollisionContour;
    mRepulsionContour = pBoundary.mRepulsionContour;
    mWrapBox = pBoundary.mWrapBox;
    mOuterBoundary = pBoundary.mOuterBoundary;
    mRepulsionDistance = pBoundary.mRepulsionDistance;
    mRepulsionAmount = pBoundary.mRepulsionAmount;
    mCollisionPath = pBoundary.mCollisionPath;
    mRepulsionPath = pBoundary.mRepulsionPath;
    
    return *this;
}

const base::String&
Boundary::name() const
{
    return mName;
}

bool
Boundary::active() const
{
    return mActive;
}

bool
Boundary::collisionActive() const
{
    return mCollisionActive;
}

bool
Boundary::repulsionActive() const
{
    return mRepulsionActive;
}

bool
Boundary::wrapActive() const
{
    return mWrapActive;
}

const vis2::Arrayf&
Boundary::vertices() const
{
    return mVertices;
}

const vis2::Vector2f&
Boundary::depth() const
{
    return mDepth;
}

const vis2::PolyLine&
Boundary::collisionContour() const
{
    return mCollisionContour;
}

const vis2::PolyLine&
Boundary::repulsionContour() const
{
    return mRepulsionContour;
}

const vis2::Array<vis2::Vector3f>&
Boundary::wrapBox() const
{
    return mWrapBox;
}

bool
Boundary::outerBoundary() const
{
    return mOuterBoundary;
}

float
Boundary::repulsionDistance() const
{
    return mRepulsionDistance;
}

float
Boundary::repulsionAmount() const
{
    return mRepulsionAmount;
}

void
Boundary::setName( const base::String& pName )
{
    mName = pName;
}

void
Boundary::setActive( bool pActive )
{
    mActive = pActive;
}

void
Boundary::setCollisionActive( bool pCollisionActive )
{
    mCollisionActive = pCollisionActive;
}

void
Boundary::setRepulsionActive( bool pRepulsionActive )
{
    mRepulsionActive = pRepulsionActive;
}

void
Boundary::setWrapActive( bool pWrapActive )
{
    mWrapActive = pWrapActive;
    
    if( mWrapActive == true ) setupWrapBox();
}

void
Boundary::setVertices( const vis2::Arrayf& pVertices )
{
    mVertices = pVertices;
    
    setupCollisionContour( mVertices );
    if( mRepulsionDistance > 0.0 ) setupRepulsionContour();
    if( mWrapActive == true ) setupWrapBox();
}

void
Boundary::setDepth( const vis2::Vector2f& pDepth )
{
    mDepth = pDepth;
    
    if( mWrapActive == true ) setupWrapBox();
}

void
Boundary::setOuterBoundary( bool pOuterBoundary )
{
    if( mOuterBoundary != pOuterBoundary )
    {
        mOuterBoundary = pOuterBoundary;
        setupRepulsionContour();
    }
    else mOuterBoundary = pOuterBoundary;
}

void
Boundary::setRepulsionDistance( float pRepulsionDistance )
{
    mRepulsionDistance = pRepulsionDistance;
    if( mRepulsionDistance > 0.0 ) setupRepulsionContour();
}

void
Boundary::setRepulsionAmount( float pRepulsionAmount )
{
    mRepulsionAmount = pRepulsionAmount;
}

bool
Boundary::checkCollision( const vis2::Vector2f pPoint ) const
{
    if( mActive == false || mCollisionActive == false ) return false;
    
    vis2::GeomTools& geomTools = vis2::GeomTools::get();
    
    bool inside = geomTools.inside( vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mCollisionContour);
    
    if( mOuterBoundary == true ) return !inside;
    else return inside;
}

bool
Boundary::checkRepulsion( const vis2::Vector2f pPoint ) const
{
    if( mActive == false || mRepulsionActive == false ) return false;
    
    vis2::GeomTools& geomTools = vis2::GeomTools::get();
    
    bool inside;
    
    if( mRepulsionDistance > 0.0 ) inside = geomTools.inside( vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mRepulsionContour);
    else inside = geomTools.inside( vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mCollisionContour);
    
    if( mOuterBoundary == true ) return !inside;
    else return inside;
}

bool
Boundary::checkWrap( const vis2::Vector3f pPoint ) const
{
    const vis2::Vector3f& wrapMinPos = mWrapBox.m[0];
    const vis2::Vector3f& wrapMaxPos = mWrapBox.m[1];
    
    //std::cout << "wrapMin " << wrapMinPos << " wrapMax " << wrapMaxPos << " pos " << pPoint << "\n";
    
    if( pPoint.x < wrapMinPos.x || pPoint.x > wrapMaxPos.x ) return true;
    if( pPoint.y < wrapMinPos.y || pPoint.y > wrapMaxPos.y ) return true;
    if( pPoint.z < wrapMinPos.z || pPoint.z > wrapMaxPos.z ) return true;
    return false;
    
}

vis2::Vector2f
Boundary::getCollisionPoint( const vis2::Vector2f pPoint )
{
    if( mActive == false || mCollisionActive == false ) return pPoint;
    
    vis2::GeomTools& geomTools = vis2::GeomTools::get();
    
    vis2::Vector3f closestPoint;
    
    geomTools.closestPoint(vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mCollisionContour, closestPoint);
    
    return vis2::Vector2f( closestPoint.x, closestPoint.y );
}

vis2::Vector2f
Boundary::getRepulsionForce( const vis2::Vector2f pPoint )
{
    if( mActive == false || mRepulsionActive == false ) return vis2::Vector2f( 0.0, 0.0 );
    
    vis2::GeomTools& geomTools = vis2::GeomTools::get();
    
    vis2::Vector3f closestPoint;
    
    if( mRepulsionDistance > 0.0 ) geomTools.closestPoint(vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mRepulsionContour, closestPoint);
    else geomTools.closestPoint(vis2::Vector3f( pPoint.x, pPoint.y, 0.0 ), mCollisionContour, closestPoint);
    
    vis2::Vector2f force = pPoint - vis2::Vector2f( closestPoint.x, closestPoint.y );
    float forceLength = force.length();
    
    if( mRepulsionDistance > 0.0 )
    {
//        if( forceLength > mRepulsionDistance ) return vis2::Vector2f(0.0, 0.0);
//        else force.setLength( forceLength * mRepulsionAmount / mRepulsionDistance );
        
        if( forceLength > mRepulsionDistance ) forceLength = mRepulsionDistance;
        force.setLength( forceLength * mRepulsionAmount / mRepulsionDistance );
    }
    
    if( mOuterBoundary == true ) force *= -1.0;
    else force *= -1.0;
    
    //std::cout << "point " << pPoint << " repContour " << mRepulsionContour << " repDist " << mRepulsionDistance << " closestPoint " << closestPoint << " force " << force << "\n";
    //std::cout << "point " << pPoint << " closestPoint " << closestPoint << " force " << force << "\n";
    
    return force;
}

vis2::Vector3f
Boundary::getWrapPoint(const vis2::Vector3f pPoint)
{
    if( mActive == false || mWrapActive == false ) return pPoint;

    vis2::Vector3f wrapPoint = pPoint;
    const vis2::Vector3f& wrapMinPos = mWrapBox.m[0];
    const vis2::Vector3f& wrapMaxPos = mWrapBox.m[1];
    const vis2::Vector3f wrapSize = wrapMaxPos - wrapMinPos;
    
    if( wrapSize.x > 0.0 )
    {
        while( wrapPoint.x < wrapMinPos.x ) wrapPoint.x += wrapSize.x;
        while( wrapPoint.x > wrapMaxPos.x ) wrapPoint.x -= wrapSize.x;
    }
    if( wrapSize.y > 0.0 )
    {
        while( wrapPoint.y < wrapMinPos.y ) wrapPoint.y += wrapSize.y;
        while( wrapPoint.y > wrapMaxPos.y ) wrapPoint.y -= wrapSize.y;
    }
    if( wrapSize.z > 0.0 )
    {
        while( wrapPoint.z < wrapMinPos.z ) wrapPoint.z += wrapSize.z;
        while( wrapPoint.z > wrapMaxPos.z ) wrapPoint.z -= wrapSize.z;
    }
    
    return wrapPoint;
}

bool
Boundary::checkDepthCollision( float pZ ) const
{
    if( mActive == false || mCollisionActive == false )  return false;
    
    bool inside = ( pZ >= mDepth.m[0] && pZ <= mDepth.m[1] );

    if( mOuterBoundary == true ) return !inside;
    else return inside;
}

bool
Boundary::checkDepthRepulsion( float pZ ) const
{
    if( mActive == false || mRepulsionActive == false ) return false;
    
    bool inside;
    
    if( mRepulsionDistance > 0.0 ) inside = pZ >= mDepth.m[0] + mRepulsionDistance && pZ <= mDepth.m[1] - mRepulsionDistance;
    else inside = ( pZ >= mDepth.m[0] && pZ <= mDepth.m[1] );
    
    if( mOuterBoundary == true ) return !inside;
    else return inside;
}

float
Boundary::getDepthCollisionPoint( float pZ ) const
{
    if( mActive == false || mCollisionActive == false )  return pZ;
    
    if( fabs(pZ - mDepth[0]) < fabs(pZ - mDepth[1]) )
    {
        return mDepth.m[0];
    }
    else
    {
        return mDepth.m[1];
    }
}

float
Boundary::getDepthRepulsionForce( float pZ ) const
{
    if( mActive == false || mRepulsionActive == false )  return 0.0;
    
    float closestZ;
    float force;
    
    if( mRepulsionDistance > 0.0 )
    {
        if( fabs(pZ - mDepth[0]) < fabs(pZ - mDepth[1]) )
        {
            if( mOuterBoundary == true ) closestZ = mDepth.m[0] + mRepulsionDistance;
            else closestZ = mDepth.m[0] - mRepulsionDistance;
        }
        else
        {
            if( mOuterBoundary == true ) closestZ = mDepth.m[1] - mRepulsionDistance;
            else closestZ = mDepth.m[1] + mRepulsionDistance;
        }
        
        
        force = pZ - closestZ;
        if( force > mRepulsionDistance ) return 0.0;
        
        force = force * mRepulsionAmount / mRepulsionDistance;
    }
    else
    {
        if( fabs(pZ - mDepth[0]) < fabs(pZ - mDepth[1]) )
        {
            if( mOuterBoundary == true ) closestZ = mDepth.m[0];
            else closestZ = mDepth.m[0];
        }
        else
        {
            if( mOuterBoundary == true ) closestZ = mDepth.m[1];
            else closestZ = mDepth.m[1];
        }
        
        
        force = pZ - closestZ;
        force *= mRepulsionAmount;
    }
    
    if( mOuterBoundary == true ) force *= -1.0;
    else force *= -1.0;
    
    return force;
}

void
Boundary::setupCollisionContour( const vis2::Arrayf& pVertices )
{
    int vertexCount = pVertices.size() / 2;
    QVector< vis2::Vector3f > vertices3D( vertexCount + 1 );
    mCollisionPath.clear();

    for(int vI=0, i2=0; vI<vertexCount; ++vI )
    {
        vertices3D[vI] = vis2::Vector3f( pVertices.m[i2++], pVertices.m[i2++], 0.0 );
        mCollisionPath << ClipperLib::IntPoint( static_cast<int>( static_cast<double>( vertices3D[vI].m[0] ) * sDouble2IntScale ), static_cast<int>( static_cast<double>( vertices3D[vI].m[1] ) * sDouble2IntScale ) );
    }
    vertices3D[vertexCount] = vis2::Vector3f( pVertices.m[0], pVertices.m[1], 0.0 );
    
    mCollisionContour = vis2::PolyLine( vertices3D );
}

void
Boundary::setupRepulsionContour()
{
    ClipperLib::Paths offsetPaths;
    ClipperLib::ClipperOffset co;
    co.AddPath(mCollisionPath, ClipperLib::jtSquare, ClipperLib::etClosedPolygon);
    
    if( mOuterBoundary == false ) co.Execute(offsetPaths, mRepulsionDistance * sDouble2IntScale);
    else co.Execute(offsetPaths, mRepulsionDistance * sDouble2IntScale * -1.0 );
    
    int pathCount = offsetPaths.size();
    double area;
    double maxArea = 0.0;
    int maxPathIndex = -1;
    
    for(int pI=0; pI<pathCount; ++pI)
    {
        area = ClipperLib::Area(offsetPaths[pI]);
        
        if( maxArea < area )
        {
            maxArea = area;
            maxPathIndex = pI;
        }
    }
    
    if( maxPathIndex < 0 )
    {
        mRepulsionContour = mCollisionContour;
        return;
    };
    
    mRepulsionPath = offsetPaths[ maxPathIndex ];
    
    int vertexCount = mRepulsionPath.size();
    QVector< vis2::Vector3f > vertices3D( vertexCount );
    double int2doubleScale = 1.0 / sDouble2IntScale;
    
    for(int vI=0; vI<vertexCount; ++vI)
    {
        ClipperLib::IntPoint& intVertex = mRepulsionPath[vI];
        vertices3D[vI] = vis2::Vector3f( static_cast<float>( static_cast<double>( intVertex.X ) * int2doubleScale ), static_cast<float>( static_cast<double>( intVertex.Y ) * int2doubleScale) , 0.0 );
    }
    
    mRepulsionContour = vis2::PolyLine( vertices3D );
    
//    std::cout << "Boundary " << mName.toStdString() << " mRepulsionContour " << mRepulsionContour << "\n";
}

void
Boundary::setupWrapBox()
{
    vis2::Vector3f& wrapMinPos = mWrapBox.m[0];
    vis2::Vector3f& wrapMaxPos = mWrapBox.m[1];
    
    wrapMinPos.z = mDepth[0];
    wrapMaxPos.z = mDepth[1];
    
    const QVector< vis2::Vector3f>& colContour = mCollisionContour.vertices();
    unsigned int colContourSize = colContour.size();
    
    if(colContourSize == 0) return;
    
    wrapMinPos.x = colContour[0].x;
    wrapMinPos.y = colContour[0].y;
    wrapMaxPos.x = colContour[0].x;
    wrapMaxPos.y = colContour[0].y;
    
    for(unsigned int vI=1; vI<colContourSize; ++vI)
    {
        if( wrapMinPos.x > colContour[vI].x ) wrapMinPos.x = colContour[vI].x;
        if( wrapMinPos.y > colContour[vI].y ) wrapMinPos.y = colContour[vI].y;
        
        if( wrapMaxPos.x < colContour[vI].x ) wrapMaxPos.x = colContour[vI].x;
        if( wrapMaxPos.y < colContour[vI].y ) wrapMaxPos.y = colContour[vI].y;
    }
}