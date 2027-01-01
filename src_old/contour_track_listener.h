/** \file contour_track_listener.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/27/14.
//
*/

#ifndef _contour_track_listener_h_
#define _contour_track_listener_h_

#include <iostream>
#include <iso_com/iso_com_includes.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <QVector>

namespace iso
{
    
#pragma mark ContourTrackData Definition
    
    class ContourTrackData
    {
    public:
        ContourTrackData();
        ContourTrackData( const ContourTrackData& pContourTrackData );
        ~ContourTrackData();
        
        const ContourTrackData& operator= ( const ContourTrackData& pContourTrackData );
        
        int mId;
        int mTrackerId;
        vis2::Arrayf mContourData;
        vis2::Arrayf mHullData;
        vis2::Arrayf mBBoxData;
        vis2::Vector3f mCOGData;
        vis2::Vector3f mMotionData;
        float mAreaData;
        float mOrientationData;
        bool mActive;
    };
    
//#pragma mark MotionBlockData Definition
//    
//class MotionBlobData
//{
//public:
//    MotionBlobData();
//    MotionBlobData( const MotionBlobData& pMotionBlobData );
//    ~MotionBlobData();
//    
//    const MotionBlobData& operator= ( const MotionBlobData& pMotionBlobData );
//    
//    vis2::Vector3f mPosition;
//    vis2::Vector3f mVelocity;
//};
    
#pragma mark ContourTrackerProperties definition
    
    class ContourTrackerProperties
    {
    public:
        ContourTrackerProperties();
        ContourTrackerProperties( const ContourTrackerProperties& pProperties );
        ~ContourTrackerProperties();
        
        const ContourTrackerProperties& operator=( const ContourTrackerProperties& pProperties );
        
        int mId;
        bool mActive;
        int mObjectIdOffset;
        vis2::Vector2f mObjectPositionScale;
        vis2::Vector3f mObjectPositionOffset;
        bool mXYFlipped;
        float mBoundaryOffset;
    };
    
#pragma mark ContourTrackListener Definition
    
    class ContourTrackListener : public com::MessageListener
    {
    public:
        ContourTrackListener();
        ~ContourTrackListener();
        
        void setMaxTrackContourCount( unsigned int pMaxTrackContourCount );
        
        void configureTracker( int pTrackerId, int pObjectIdOffset, const vis2::Vector3f& pPositionScale, const vis2::Vector3f& pPositionOffset, bool pXYFlipped );
        void setActive( unsigned int pTrackerId, bool pActive );
        void setPositionScale( unsigned int pTrackerId, const vis2::Vector3f& pPosScale );
        void setPositionOffset( unsigned int pTrackerId, const vis2::Vector3f& pPosOffset );
        void setXYFlipped( unsigned int pTrackerId, bool pXYFlipped );
        void setBoundaryOffset( unsigned int pTrackerId, float pBoundaryOffset );
        
        void notify(const com::Message& pMessage);
        
    protected:
        long mPrevTrackMessageId;
        int mMaxTrackContourCount;
        
        ContourTrackData mContourTrackData;
        
        QHash< int, ContourTrackerProperties > mContourTrackerProperyMap;
        int mActiveTrackObjectCount;
        QVector< ContourTrackData > mContourTrackObjects;
        QVector< int > mContourTimeouts;
        int mContourMaxTimeout;
        //QVector< MotionBlob > mMotionBlobs;
        
        void updateTrackData( com::Message& pMessage );
        void sortTrackData();
        //void updateTrackHulls();
        void updateTrackBoundaries();
        vis2::Arrayf offsetContour( const vis2::Arrayf& pContour, float pOffset );
    
        bool mUpdateBlocked;
    };
    
};


#endif
