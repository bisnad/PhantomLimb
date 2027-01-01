/** \file boundary.h
//  
//  boundary providing repulsion and collision checks
//  if repulsionDistance is greater than zero, the repulsion check will be done within the repulsion region of the boundary, otherwise within the enire boundary
//
//  Created by Daniel Bisig on 4/24/14.
//
*/

#ifndef _boundary_h_
#define _boundary_h_

#include <iostream>
#include <iso_visual2/iso_vis_array.h>
#include <iso_visual2/iso_vis_geom_polyline.h>
#include "clipper.hpp"  

namespace iso
{

class Boundary
{
public:
    Boundary( const base::String& pName, const vis2::Arrayf& pVertices, const vis2::Vector2f& pDepth = vis2::Vector2f(0.0, 1.0), bool pOuterBoundary = true, float pRepulsionDistance = -1.0, float pRepulsionAmount = -1.0 );
    Boundary( const Boundary& pBoundary );
    ~Boundary();
    
    const Boundary& operator=( const Boundary& pBoundary );
    
    const base::String& name() const;
    bool active() const;
    bool collisionActive() const;
    bool repulsionActive() const;
    bool wrapActive() const;
    const vis2::Arrayf& vertices() const;
    const vis2::PolyLine& collisionContour() const;
    const vis2::PolyLine& repulsionContour() const;
    const vis2::Vector2f& depth() const;
    const vis2::Array<vis2::Vector3f>& wrapBox() const;
    bool outerBoundary() const;
    float repulsionDistance() const;
    float repulsionAmount() const;
    
    void setName( const base::String& pName );
    void setActive( bool pActive );
    void setCollisionActive( bool pCollisionActive );
    void setRepulsionActive( bool pRepulsionActive );
    void setWrapActive( bool pWrapActive );
    
    void setVertices( const vis2::Arrayf& pVertices );
    void setDepth( const vis2::Vector2f& pDepth );
    void setOuterBoundary( bool pOuterBoundary );
    void setRepulsionDistance( float pRepulsionDistance );
    void setRepulsionAmount( float pRepulsionAmount );
    
    bool checkCollision( const vis2::Vector2f pPoint ) const;
    bool checkRepulsion( const vis2::Vector2f pPoint ) const;
    bool checkWrap( const vis2::Vector3f pPoint ) const;
    vis2::Vector2f getCollisionPoint( const vis2::Vector2f pPoint );
    vis2::Vector2f getRepulsionForce( const vis2::Vector2f pPoint );
    vis2::Vector3f getWrapPoint( const vis2::Vector3f pPoint );
    
    bool checkDepthCollision( float pZ ) const;
    bool checkDepthRepulsion( float pZ ) const;
    float getDepthCollisionPoint( float pZ ) const;
    float getDepthRepulsionForce( float pZ ) const;
    
protected:
    static double sDouble2IntScale;
    
    base::String mName;
    bool mActive;
    bool mCollisionActive;
    bool mRepulsionActive;
    bool mWrapActive;
    vis2::Arrayf mVertices;
    vis2::PolyLine mCollisionContour;
    vis2::PolyLine mRepulsionContour;
    vis2::Vector2f mDepth;
    vis2::Array<vis2::Vector3f> mWrapBox;
    bool mOuterBoundary;
    float mRepulsionDistance;
    float mRepulsionAmount;
    
    ClipperLib::Path mCollisionPath;
    ClipperLib::Path mRepulsionPath;
    
    void setupCollisionContour( const vis2::Arrayf& pVertices );
    void setupRepulsionContour();
    void setupWrapBox();
};
    
};

#endif
