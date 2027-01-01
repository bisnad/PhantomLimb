/** \file contour_track_listener.cpp
//
//  Plant
//
//  Created by Daniel Bisig on 4/27/14.
//
*/

#include "contour_track_listener.h"

#include "body_simulation.h"
#include "serialize_tools.h"
#include <QStringList.h>
#include "body_simulation.h"
#include "set_boundary_contour_event.h"

using namespace iso;

#pragma mark ContourTrackData Implementation

ContourTrackData::ContourTrackData()
: mId(-1)
, mTrackerId(-1)
, mContourData(6)
, mHullData(6)
, mBBoxData(4)
, mCOGData( 0.0, 0.0, 0.0 )
, mMotionData( 0.0, 0.0, 0.0 )
, mAreaData( 0.0 )
, mOrientationData( 0.0 )
, mActive(false)
{}

ContourTrackData::ContourTrackData( const ContourTrackData& pContourTrackData )
: mId(pContourTrackData.mId)
, mTrackerId(pContourTrackData.mTrackerId)
, mContourData(pContourTrackData.mContourData)
, mHullData(pContourTrackData.mHullData)
, mBBoxData( pContourTrackData.mBBoxData )
, mCOGData( pContourTrackData.mCOGData )
, mMotionData( pContourTrackData.mMotionData )
, mAreaData( pContourTrackData.mAreaData )
, mOrientationData( pContourTrackData.mOrientationData )
, mActive(pContourTrackData.mActive)
{}

ContourTrackData::~ContourTrackData()
{}

const ContourTrackData&
ContourTrackData::operator= ( const ContourTrackData& pContourTrackData )
{
    mId = pContourTrackData.mId;
    mTrackerId = pContourTrackData.mTrackerId;
    mContourData = pContourTrackData.mContourData;
    mHullData = pContourTrackData.mHullData;
    mBBoxData = pContourTrackData.mBBoxData;
    mCOGData = pContourTrackData.mCOGData;
    mMotionData = pContourTrackData.mMotionData;
    mAreaData = pContourTrackData.mAreaData;
    mOrientationData = pContourTrackData.mOrientationData;
    mActive = pContourTrackData.mActive;
    
    return *this;
}

//#pragma mark MotionBlockData Implementation
//
//MotionBlobData::MotionBlobData()
//{}
//
//MotionBlobData::MotionBlobData( const MotionBlobData& pMotionBlobData )
//: mPosition( pMotionBlobData.mPosition )
//, mVelocity( pMotionBlobData.mPosition )
//{}
//
//MotionBlobData::~MotionBlobData()
//{}
//    
//const MotionBlobData&
//MotionBlobData::operator= ( const MotionBlobData& pMotionBlobData )
//{
//    mPosition = pMotionBlobData.mPosition;
//    mVelocity = pMotionBlobData.mPosition;
//    
//    return *this;
//}

#pragma mark ObjectTrackerProperties Implementation

ContourTrackerProperties::ContourTrackerProperties()
: mId( 0 )
, mActive( false )
, mObjectIdOffset( 0 )
, mObjectPositionScale( 1.0, 1.0 )
, mObjectPositionOffset( 0.0, 0.0, 0.0 )
, mXYFlipped(false)
, mBoundaryOffset( 0.0 )
{}

ContourTrackerProperties::ContourTrackerProperties( const ContourTrackerProperties& pProperties )
: mId( pProperties.mId )
, mActive( pProperties.mActive )
, mObjectIdOffset( pProperties.mObjectIdOffset )
, mObjectPositionScale( pProperties.mObjectPositionScale )
, mObjectPositionOffset( pProperties.mObjectPositionOffset )
, mXYFlipped( pProperties.mXYFlipped )
, mBoundaryOffset( pProperties.mBoundaryOffset )
{}

ContourTrackerProperties::~ContourTrackerProperties()
{}

const ContourTrackerProperties&
ContourTrackerProperties::operator=( const ContourTrackerProperties& pProperties )
{
    mId = pProperties.mId;
    mActive = pProperties.mActive;
    mObjectIdOffset = pProperties.mObjectIdOffset;
    mObjectPositionScale = pProperties.mObjectPositionScale;
    mObjectPositionOffset = pProperties.mObjectPositionOffset;
    mXYFlipped = pProperties.mXYFlipped;
    mBoundaryOffset = pProperties.mBoundaryOffset;
    
    return *this;
}

#pragma mark ContourTrackListener Implementation

ContourTrackListener::ContourTrackListener()
: mUpdateBlocked( false )
, mContourMaxTimeout( 20 )
{
    setMaxTrackContourCount( 10 );
    
    configureTracker( 0, 0, vis2::Vector3f(1.0, -1.0, 1.0), vis2::Vector3f(0.0, 1.0, 0.0), false );
}

ContourTrackListener::~ContourTrackListener()
{}

void
ContourTrackListener::setMaxTrackContourCount( unsigned int pMaxTrackContourCount )
{
    mMaxTrackContourCount = pMaxTrackContourCount;
    mContourTrackObjects.resize(mMaxTrackContourCount);
    mContourTimeouts.resize(mMaxTrackContourCount);
    
    for(int i=0; i<mMaxTrackContourCount; ++i)
    {
        mContourTimeouts[i] = 0;
        mContourTrackObjects[i].mId = i;
    }
}

void
ContourTrackListener::configureTracker( int pTrackerId, int pObjectIdOffset, const vis2::Vector3f& pPositionScale, const vis2::Vector3f& pPositionOffset, bool pXYFlipped )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) )
    {
        ContourTrackerProperties& trackerProperties = mContourTrackerProperyMap[pTrackerId];
        trackerProperties.mId = pTrackerId;
        trackerProperties.mActive = true;
        trackerProperties.mObjectIdOffset = pObjectIdOffset;
        trackerProperties.mObjectPositionScale = pPositionScale;
        trackerProperties.mObjectPositionOffset = pPositionOffset;
        trackerProperties.mXYFlipped = pXYFlipped;
    }
    else
    {
        ContourTrackerProperties trackerProperties;
        trackerProperties.mId = pTrackerId;
        trackerProperties.mActive = true;
        trackerProperties.mObjectIdOffset = pObjectIdOffset;
        trackerProperties.mObjectPositionScale = pPositionScale;
        trackerProperties.mObjectPositionOffset = pPositionOffset;
        trackerProperties.mXYFlipped = pXYFlipped;
        
        mContourTrackerProperyMap.insert( pTrackerId, trackerProperties );
    }
}

void
ContourTrackListener::setActive( unsigned int pTrackerId, bool pActive )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) == false ) return;
    
    mContourTrackerProperyMap[pTrackerId].mActive = pActive;
}

void
ContourTrackListener::setPositionScale( unsigned int pTrackerId, const vis2::Vector3f& pPosScale )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) == false ) return;
    
    mContourTrackerProperyMap[pTrackerId].mObjectPositionScale = pPosScale;
}

void
ContourTrackListener::setPositionOffset( unsigned int pTrackerId, const vis2::Vector3f& pPosOffset )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) == false ) return;
    
    mContourTrackerProperyMap[pTrackerId].mObjectPositionOffset = pPosOffset;
}

void
ContourTrackListener::setXYFlipped( unsigned int pTrackerId, bool pXYFlipped )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) == false ) return;
    
    mContourTrackerProperyMap[pTrackerId].mXYFlipped = pXYFlipped;
}

void
ContourTrackListener::setBoundaryOffset( unsigned int pTrackerId, float pBoundaryOffset )
{
    if( mContourTrackerProperyMap.contains( pTrackerId ) == false ) return;
    
    mContourTrackerProperyMap[pTrackerId].mBoundaryOffset = pBoundaryOffset;
}

void
ContourTrackListener::notify(const com::Message& pMessage)
{
    //std::cout << "ContourTrackListener::notify(const com::Message& pMessage) begin\n";
    
    //std::cout << "mUpdateBlocked " << mUpdateBlocked << "\n";
    
    if( mUpdateBlocked == true ) return;
    mUpdateBlocked = true;
     
    try
    {
		if(pMessage.valueGroupCount() < 2) return;
        
        if( mPrevTrackMessageId == ( pMessage.values<long>(0) )[0] )
        {
            mUpdateBlocked = false;
            return;
        }
        mPrevTrackMessageId = ( pMessage.values<long>(0) )[0];
        
//        if(pMessage.valueGroupCount() > 2)
//        std::cout << "mess 0 " << ( pMessage.values<long>(0) )[0] << "\n";
//        std::cout << "mess 1 " << ( pMessage.values<int>(1) )[0] << "\n";
//        std::cout << "mess 2 " << ( pMessage.values<int>(2) )[0] << "\n";
        
        com::Message message = pMessage;
            
//        std::cout << "message " << message << "\n";
        
        updateTrackData(message);
        sortTrackData();
//        updateTrackHulls();
        updateTrackBoundaries();
    }
    catch( com::ComException& e )
    {
        mUpdateBlocked = false;
        std::cout << e << "\n";
    }
    
//    // debug
//    int trackObjectCount = mContourTrackObjects.size();
//    for(int tI=0; tI<trackObjectCount; ++tI)
//    {
//        std::cout << "tI " << tI << " ob " << &(mContourTrackObjects[tI]) << " id " << mContourTrackObjects[tI].mId  << " timeout " <<  mContourTimeouts[tI] << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
//    }
    
    //std::cout << "ContourTrackListener::notify(const com::Message& pMessage) end\n";
    
    mUpdateBlocked = false;
}

void
ContourTrackListener::updateTrackData(com::Message& pMessage)
{
	try
	{        
		//std::cout << "ContourTrackListener::updateTrackData(com::Message& pMessage) begin\n";
		
        //std::cout << "valueGroupCount " << pMessage.valueGroupCount() << "\n";
        
		int messageOffset = 2;
		int trackObjectValueGroupCount = 9;
		int valueGroupIndex = messageOffset;
        
        vis2::Vector2f vec;

		mActiveTrackObjectCount = 0;
		int trackObjectCount = mContourTrackObjects.size();
		for(int tI=0; tI<trackObjectCount; ++tI)
        {
            mContourTimeouts[tI] += 1;
            
            if( mContourTimeouts[tI] >= mContourMaxTimeout )
            {
                mContourTimeouts[tI] = mContourMaxTimeout;
                mContourTrackObjects[tI].mActive = false;
            }
        }
		
		while(true)
		{
			//std::cout << "valueGroupIndex " << valueGroupIndex << " valueGroupCount " << pMessage.valueGroupCount() << "\n";
			
			//if( pMessage.valueGroupCount() < valueGroupIndex + trackObjectValueGroupCount ) break;
			if( pMessage.valueGroupCount() <= valueGroupIndex + 1 )
			{
				//std::cout << "valueCount too small: abort data tracking\n";
				
				break;
			}
			else if( pMessage.valueGroupCount() >= valueGroupIndex + trackObjectValueGroupCount )// do the track object stuff
			{
                ////////////////
                // tracker id //
                ////////////////
                
                int trackerId = ( pMessage.values<int>(valueGroupIndex++) )[0];
                
                //std::cout << "trackerId " << trackerId <<  "\n";
                
                if( mContourTrackerProperyMap.contains( trackerId ) == false )
                {
                    break;
                }
                
                ContourTrackerProperties& trackerProperties = mContourTrackerProperyMap[trackerId];
                int objectIdOffset = trackerProperties.mObjectIdOffset;
                const vis2::Vector2f& positionScale = trackerProperties.mObjectPositionScale;
                const vis2::Vector3f& positionOffset = trackerProperties.mObjectPositionOffset;
                bool xyFlipped = trackerProperties.mXYFlipped;
                
                /////////////////////
                // track object id //
                /////////////////////
                
                int trackObjectId = ( pMessage.values<int>(valueGroupIndex++) )[0] + objectIdOffset;
                
                //std::cout << "trackObjectId " << trackObjectId <<  "\n";
                
				if( trackObjectId < mContourTrackObjects.size() )
				{
                    mContourTimeouts[trackObjectId] = 0;
                    
                    ContourTrackData& trackObject = mContourTrackObjects[trackObjectId];
                    trackObject.mTrackerId = trackerId;
                    trackObject.mId = trackObjectId;
 					trackObject.mActive = true;
                    
                    //std::cout << "trackerId " << trackObject.mTrackerId << " track object id " << trackObject.mId <<  "\n";
					
//					std::cout << "act object nr " << mActiveTrackObjectCount << " ptr " << &trackObject << " track object id: " << trackObject.mId << "\n";

					//////////////////////////
					// track object contour //
					//////////////////////////
					
					int contourValueCount = pMessage.valueCount(valueGroupIndex);
					const float* contourValues = pMessage.values<float>(valueGroupIndex++);
					
					trackObject.mContourData.setSize( contourValueCount );
					
					float* contourData = trackObject.mContourData.m;
					
                    if( xyFlipped == false )
                    {
                        for(unsigned int i=0; i<contourValueCount; i += 2)
                        {
                            contourData[i] = positionOffset.m[0] + contourValues[i] * positionScale.m[0];
                            contourData[i+1] = positionOffset.m[1] + contourValues[i+1] * positionScale.m[1];
                            
                            //std::cout << "contour " << i << " orig " <<  contourValues[i] << " " << contourValues[i+1] << " corr " << contourData[i] << " " << contourData[i+1] << "\n";
                        }
                    }
                    else
                    {
                        for(unsigned int i=0; i<contourValueCount; i += 2)
                        {
                            contourData[i] = positionOffset.m[1] + contourValues[i+1] * positionScale.m[1];
                            contourData[i+1] = positionOffset.m[0] + contourValues[i] * positionScale.m[0];
                            
                            //std::cout << "contour " << i << " orig " <<  contourValues[i] << " " << contourValues[i+1] << " corr " << contourData[i] << " " << contourData[i+1] << "\n";
                        }
                    }
                    
                    //std::cout << "track object " << trackObject.mId << " contour " << trackObject.mContourData << "\n";
                    
					///////////////////////
					// track object hull //
					///////////////////////
					
					int hullValueCount = pMessage.valueCount(valueGroupIndex);
					const float* hullValues = pMessage.values<float>(valueGroupIndex++);
                    
					trackObject.mHullData.setSize( hullValueCount );
					
					float* hullData = trackObject.mHullData.m;
					
                    if( xyFlipped == false )
                    {
                        for(unsigned int i=0; i<hullValueCount; i += 2)
                        {
                            hullData[i] = positionOffset.m[0] + hullValues[i] * positionScale.m[0];
                            hullData[i+1] = positionOffset.m[1] + hullValues[i+1] * positionScale.m[1];
                            
                            //std::cout << "hull " << i << " orig " <<  hullValues[i] << " " << hullValues[i+1] << " corr " << hullData[i] << " " << hullData[i+1] << "\n";
                        }
                    }
                    else
                    {
                        for(unsigned int i=0; i<hullValueCount; i += 2)
                        {
                            hullData[i] = positionOffset.m[1] + hullValues[i] * positionScale.m[1];
                            hullData[i+1] = positionOffset.m[0] + hullValues[i+1] * positionScale.m[0];
                            
                            //std::cout << "hull " << i << " orig " <<  hullValues[i] << " " << hullValues[i+1] << " corr " << hullData[i] << " " << hullData[i+1] << "\n";
                        }
                    }
                    
                    //std::cout << "track object " << trackObject.mId << " hull " << trackObject.mHullData << "\n";
                    
                    //std::cout << "track object " << trackObject.mId << " hull count " << trackObject.mHullData.size() / 2 << "\n";
					
					///////////////////////
					// track object bbox //
					///////////////////////
					
                    int bboxValueCount = pMessage.valueCount(valueGroupIndex);
					const float* bboxValues = pMessage.values<float>(valueGroupIndex++);
                                        
                    trackObject.mBBoxData.setSize( bboxValueCount );
					
					float* bboxData = trackObject.mBBoxData.m;
                    
                    if( xyFlipped == false )
                    {
                        for(unsigned int i=0; i<bboxValueCount; i += 2)
                        {
                            bboxData[i] = positionOffset.m[0] + bboxValues[i] * positionScale.m[0];
                            bboxData[i+1] = positionOffset.m[1] + bboxValues[i+1] * positionScale.m[1];
                            
                            //std::cout << "bbox " << i << " orig " <<  bboxValues[i] << " " << bboxValues[i+1] << " corr " << bboxData[i] << " " << bboxData[i+1] << "\n";
                        }
                    }
                    else
                    {
                        for(unsigned int i=0; i<bboxValueCount; i += 2)
                        {
                            bboxData[i] = positionOffset.m[1] + bboxValues[i] * positionScale.m[1];
                            bboxData[i+1] = positionOffset.m[0] + bboxValues[i+1] * positionScale.m[0];
                            
                            //std::cout << "bbox " << i << " orig " <<  bboxValues[i] << " " << bboxValues[i+1] << " corr " << bboxData[i] << " " << bboxData[i+1] << "\n";
                        }
                    }
                    
                    //std::cout << "track object " << trackObject.mId << " bbox " << trackObject.mBBoxData << "\n";
					
					///////////////////////
					// track object area //
					///////////////////////
					
					trackObject.mAreaData = ( pMessage.values<float>(valueGroupIndex++) )[0];
					
                    //std::cout << "track object area: " << trackObject.mAreaData << "\n";
					
					//////////////////////
					// track object cog //
					//////////////////////
					
					const float* cogValues = pMessage.values<float>(valueGroupIndex++);
					
                    if( xyFlipped == false )
                    {
                        trackObject.mCOGData.m[0] = positionOffset.m[0] + cogValues[0] * positionScale.m[0];
                        trackObject.mCOGData.m[1] = positionOffset.m[1] + cogValues[1] * positionScale.m[1];
                        trackObject.mCOGData.m[2] = positionOffset.m[2];
                    }
                    else
                    {
                        trackObject.mCOGData.m[0] = positionOffset.m[0] + cogValues[1] * positionScale.m[0];
                        trackObject.mCOGData.m[1] = positionOffset.m[1] + cogValues[0] * positionScale.m[1];
                        trackObject.mCOGData.m[2] = positionOffset.m[2];
                    }
					
					
					//std::cout << "track object cog: " << trackObject.mCOGData << "\n";
					
					//////////////////////////////
					// track object orientation //
					//////////////////////////////
					
                    // TODO: deal with coordinate flipping
                    
					trackObject.mOrientationData = ( pMessage.values<float>(valueGroupIndex++) )[0];
					
					//std::cout << "track object orientation: " << trackObject.mOrientationData << "\n";
					
					//////////////////////////////
					// track object motion data //
					//////////////////////////////
					
                    const float* motionValues = pMessage.values<float>(valueGroupIndex++);
                    
                    if( xyFlipped == false )
                    {
                        trackObject.mMotionData.m[0] = positionOffset.m[0] + motionValues[0] * positionScale.m[0];
                        trackObject.mMotionData.m[1] = positionOffset.m[1] + motionValues[1] * positionScale.m[1];
                        trackObject.mMotionData.m[2] = 0.0;
                    }
                    else
                    {
                        trackObject.mMotionData.m[0] = positionOffset.m[0] + motionValues[1] * positionScale.m[0];
                        trackObject.mMotionData.m[1] = positionOffset.m[1] + motionValues[0] * positionScale.m[1];
                        trackObject.mMotionData.m[2] = 0.0;
                    }
					
					//std::cout << "track object motion: " << trackObject.mMotionData << "\n";
				}
				else
				{
					valueGroupIndex += trackObjectValueGroupCount;
				}
				
			}
			else
			{
				break;
			}
			
		}
		
		//std::cout << "ContourTrackListener::updateTrackData(com::Message& pMessage) end\n";
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

void
ContourTrackListener::sortTrackData()
{
    //    std::cout << "ContourTrackListener::sortTrackData() begin\n";
    
    int trackObjectCount = mContourTrackObjects.size();
    int trackerPropertyCount = mContourTrackerProperyMap.size();
    
    if( trackObjectCount == 0 ) return;
    if( trackerPropertyCount == 0 ) return;
    
//    // debug
//    std::cout << "unsorted track objects\n";
//    
//    for(int tI=0; tI<trackObjectCount; ++tI)
//    {
//        //        std::cout << "tI " << tI << " ob " << &(mContourTrackObjects[tI]) << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
//        std::cout << "tI " << tI << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
//    }
//    // debug done
    

    vis2::Array<int> trackerIds(trackerPropertyCount);
    vis2::Array<int> objectIdOffsets(trackerPropertyCount);
    
    QHashIterator<int, ContourTrackerProperties> trackerPropertyIter( mContourTrackerProperyMap );
    
    int trackerIndex=0;
    while (trackerPropertyIter.hasNext())
    {
        trackerPropertyIter.next();
        
        trackerIds[trackerIndex] = trackerPropertyIter.key();
        objectIdOffsets[trackerIndex] = trackerPropertyIter.value().mObjectIdOffset;
        
        ++trackerIndex;
    }
    
    if( trackerPropertyCount == 1 )
    {
        int activeObjectCount = 0;
        
        for(int tI=0; tI<trackObjectCount; ++tI)
        {
            if( mContourTrackObjects[tI].mActive == true ) activeObjectCount++;
            else break;
        }
        
        if( activeObjectCount == 0 ) return;
        
        vis2::Array<int> sortedObjectIndices;
        sortedObjectIndices.setSize(activeObjectCount);
        for(int i=0; i<activeObjectCount; ++i) sortedObjectIndices[i] = i;
        bool sorted = false;
        
        while( sorted == false )
        {
            sorted = true;

            for(int tI=1; tI<activeObjectCount; ++tI)
            {
                if( mContourTrackObjects[ sortedObjectIndices[tI - 1] ].mCOGData.m[0] > mContourTrackObjects[ sortedObjectIndices[tI] ].mCOGData.m[0] )
                {
                    int tmpIndex = sortedObjectIndices[tI - 1];
                    sortedObjectIndices[tI - 1] = sortedObjectIndices[tI];
                    sortedObjectIndices[tI] = tmpIndex;
                    
                    sorted = false;
                }
            }
        }
        
//        // debug
//        std::cout << "sorted indices:\n";
//        for(int i=0; i<activeObjectCount; ++i) std::cout << "i " << i << " " << sortedObjectIndices[i] << "\n";
//        // debug done
        
        // reassign ids
        for(int tI=0; tI<activeObjectCount; ++tI)  mContourTrackObjects[ tI ].mId = sortedObjectIndices[tI];
        for(int tI=activeObjectCount; tI<trackObjectCount; ++tI) mContourTrackObjects[ tI ].mId = tI;
    }
    else
    {
        for(trackerIndex=1; trackerIndex<trackerPropertyCount; ++trackerIndex)
        {
            int trackObjectStartIndex = objectIdOffsets[trackerIndex - 1];
            int trackObjectEndIndex = objectIdOffsets[trackerIndex];
            
            //std::cout << "tracker " << trackerIndex - 1 << " startIndex " << trackObjectStartIndex << " endIndex " << trackObjectEndIndex << "\n";
            
            int activeObjectCount = 0;
            
            for(int tI=trackObjectStartIndex; tI<trackObjectEndIndex; ++tI)
            {
                if( mContourTrackObjects[tI].mActive == true ) activeObjectCount++;
                else break;
            }
            
            if( activeObjectCount == 0 ) continue;
            
            vis2::Array<int> sortedObjectIndices;
            sortedObjectIndices.setSize(activeObjectCount);
            for(int i=0, tI=trackObjectStartIndex; i<activeObjectCount; ++i, ++tI) sortedObjectIndices[i] = tI;
            bool sorted = false;
            
//            // debug
//            std::cout << "unsorted indices:\n";
//            for(int i=0; i<activeObjectCount; ++i) std::cout << "i " << i << " " << sortedObjectIndices[i] << " cog " << mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] << "\n";
//            // debug done
            
            while( sorted == false )
            {
                sorted = true;
                
                for(int i=1; i<activeObjectCount; ++i)
                {
//                    std::cout << "i-1 " << (i-1) << " si-1 " << sortedObjectIndices[i-1] << " cog " << mContourTrackObjects[ sortedObjectIndices[i-1] ].mCOGData.m[0] << " i " << i << " si " <<sortedObjectIndices[i] << " cog " << mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] << "\n";
                    
                    if( mContourTrackObjects[ sortedObjectIndices[i-1] ].mCOGData.m[0] > mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] )
                    {
                        int tmpIndex = sortedObjectIndices[i - 1];
                        sortedObjectIndices[i - 1] = sortedObjectIndices[i];
                        sortedObjectIndices[i] = tmpIndex;
                        
//                        std::cout << "swap si-1 " << sortedObjectIndices[i-1] << " cog " << mContourTrackObjects[ sortedObjectIndices[i-1] ].mCOGData.m[0] << " si " <<sortedObjectIndices[i] << " cog " << mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] << "\n";
//                        // debug
//                        std::cout << "   new indices:\n";
//                        for(int i=0; i<activeObjectCount; ++i) std::cout << "   i " << i << " " << sortedObjectIndices[i] << " cog " << mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] << "\n";
//                        // debug done
                        
                        sorted = false;
                    }
                }
            }
            
//            // debug
//            std::cout << "sorted indices:\n";
//            for(int i=0; i<activeObjectCount; ++i) std::cout << "i " << i << " " << sortedObjectIndices[i] << " cog " << mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] << "\n";
//            // debug done
            
            // reassign ids
            
            //std::cout << "reassign ids\n";
            //std::cout << "active objects\n";
            
            for(int i=0, tI=trackObjectStartIndex; i<activeObjectCount; ++i, ++tI)
            {
                //std::cout << "i " << i << " tI " << tI << " oldId " << mContourTrackObjects[ tI ].mId << " sortedId " << sortedObjectIndices[i];
                
                //mContourTrackObjects[ tI ].mId = sortedObjectIndices[i];
                
                mContourTrackObjects[ sortedObjectIndices[i] ].mId = tI;
                
                //std::cout << " newId " << mContourTrackObjects[ tI ].mId << "\n";
            }
            
            //std::cout << "inactive objects\n";
            
            for(int tI=trackObjectStartIndex + activeObjectCount; tI<trackObjectEndIndex; ++tI)
            {
                //std::cout << "tI " << tI << " oldId " << mContourTrackObjects[ tI ].mId;
                
                mContourTrackObjects[ tI ].mId = tI;
                
                //std::cout << " newId " << mContourTrackObjects[ tI ].mId << "\n";
            }
        }
        
        int trackObjectStartIndex = objectIdOffsets[trackerPropertyCount - 1];
        int trackObjectEndIndex = trackObjectCount;

        //std::cout << "tracker " << trackerPropertyCount - 1 << " startIndex " << trackObjectStartIndex << " endIndex " << trackObjectEndIndex << "\n";
        
        int activeObjectCount = 0;
        
        for(int tI=trackObjectStartIndex; tI<trackObjectEndIndex; ++tI)
        {
            if( mContourTrackObjects[tI].mActive == true ) activeObjectCount++;
            else break;
        }
        
        if( activeObjectCount > 0 )
        {
            vis2::Array<int> sortedObjectIndices;
            sortedObjectIndices.setSize(activeObjectCount);
            for(int i=0, tI=trackObjectStartIndex; i<activeObjectCount; ++i, ++tI) sortedObjectIndices[i] = tI;
            bool sorted = false;
            
            while( sorted == false )
            {
                sorted = true;
                
                for(int i=1; i<activeObjectCount; ++i)
                {
                    if( mContourTrackObjects[ sortedObjectIndices[i-1] ].mCOGData.m[0] > mContourTrackObjects[ sortedObjectIndices[i] ].mCOGData.m[0] )
                    {
                        int tmpIndex = sortedObjectIndices[i - 1];
                        sortedObjectIndices[i - 1] = sortedObjectIndices[i];
                        sortedObjectIndices[i] = tmpIndex;
                        
                        sorted = false;
                    }
                }
            }
            
//            // debug
//            std::cout << "sorted indices:\n";
//            for(int i=0; i<activeObjectCount; ++i) std::cout << "i " << i << " " << sortedObjectIndices[i] << "\n";
//            // debug done
            
            // reassign ids
            for(int i=0, tI=trackObjectStartIndex; i<activeObjectCount; ++i, ++tI)  mContourTrackObjects[ tI ].mId = sortedObjectIndices[i];
            for(int tI=trackObjectStartIndex + activeObjectCount; tI<trackObjectEndIndex; ++tI) mContourTrackObjects[ tI ].mId = tI;
        }

    }
    
//    // debug
//    std::cout << "sorted track objects\n";
//    
//    for(int tI=0; tI<trackObjectCount; ++tI)
//    {
////        std::cout << "tI " << tI << " ob " << &(mContourTrackObjects[tI]) << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
//        std::cout << "tI " << tI << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
//    }
//    // debug done
    
    //    std::cout << "ContourTrackListener::sortTrackData() end\n";
}

//void
//ContourTrackListener::sortTrackData()
//{
////    std::cout << "ContourTrackListener::sortTrackData() begin\n";
//    
//    // reassign contour track object ids according to x pos
//    int trackObjectCount = mContourTrackObjects.size();
//
//    int activeObjectCount = 0;
//    for(int tI=0; tI<trackObjectCount; ++tI)
//    {
//        if( mContourTrackObjects[tI].mActive == true ) activeObjectCount++;
//        else break;
//    }
//    
////    std::cout << "activeObjectCount " << activeObjectCount << "\n";
//    
////    // debug
////    std::cout << "unsorted track objects\n";
////    for(int tI=0; tI<activeObjectCount; ++tI)
////    {
////        std::cout << "tI " << tI << " ob " << &(mContourTrackObjects[tI]) << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
////    }
////    // debug done
//    
//    bool sorted = false;
//    int* sortedTrackObjectIndices = new int[activeObjectCount];
//    for(int tI=0; tI<activeObjectCount; ++tI) sortedTrackObjectIndices[tI] = tI;
//    
//    while( sorted == false )
//    {
//        sorted = true;
//        
//        for(int tI=1; tI<activeObjectCount; ++tI)
//        {
//            if( mContourTrackObjects[ sortedTrackObjectIndices[tI - 1] ].mCOGData.m[0] > mContourTrackObjects[ sortedTrackObjectIndices[tI] ].mCOGData.m[0] )
//            {
//                //std::cout << "tI-1 " << tI-1 << " x " << mContourTrackObjects[ sortedTrackObjectIndices[tI - 1] ].mCOGData.m[0] << " tI " << tI << " x " << mContourTrackObjects[ sortedTrackObjectIndices[tI] ].mCOGData.m[0] << "\n";
//                
//                int tmpIndex = sortedTrackObjectIndices[tI - 1];
//                sortedTrackObjectIndices[tI - 1] = sortedTrackObjectIndices[tI];
//                sortedTrackObjectIndices[tI] = tmpIndex;
//                
//                sorted = false;
//            }
//        }
//    }
//    
//    // reassign ids
//    for(int tI=0; tI<activeObjectCount; ++tI)  mContourTrackObjects[ tI ].mId = sortedTrackObjectIndices[tI];
//    for(int tI=activeObjectCount; tI<trackObjectCount; ++tI) mContourTrackObjects[ tI ].mId = tI;
//    
////    // debug
////    std::cout << "sorted track objects\n";
////    for(int tI=0; tI<activeObjectCount; ++tI)
////    {
////        std::cout << "tI " << tI << " ob " << &(mContourTrackObjects[tI]) << " id " << mContourTrackObjects[tI].mId << " active " << mContourTrackObjects[tI].mActive << " cog " << mContourTrackObjects[tI].mCOGData << "\n";
////    }
////    // debug done
//    
//    delete [] sortedTrackObjectIndices;
//    
////    std::cout << "ContourTrackListener::sortTrackData() end\n";
//}

//void
//ContourTrackListener::updateTrackBoundaries()
//{
//    BodySimulation& bodySim = BodySimulation::get();
//    Boundary* boundary;
//
//    base::String boundaryBaseName( "trackBoundary" );
//    
//    for(int tI=0; tI<mMaxTrackContourCount; ++tI)
//    {
//        ContourTrackData& trackData = mContourTrackObjects[tI];
//        
//        if( trackData.mActive == false ) continue;
//        
//        base::String boundaryName = base::String("%1%2").arg(boundaryBaseName).arg(trackData.mId);
//        
//        boundary = bodySim.boundary( boundaryName );
//        
//        if( boundary == NULL ) continue;
//        
//        bodySim.event().addEvent( new SetBoundaryContourEvent(boundaryName, trackData.mContourData) );
//    }
//}

//void
//ContourTrackListener::updateTrackHulls()
//{
//    BodySimulation& bodySim = BodySimulation::get();
//    
//    for(int tI=0; tI<mMaxTrackContourCount; ++tI)
//    {
//        ContourTrackData& trackData = mContourTrackObjects[tI];
//        
//        if( mContourTrackerProperyMap.contains( trackData.mTrackerId ) == false ) continue;
//        
//        bodySim.updateHull(trackData);
//    }
//}

void
ContourTrackListener::updateTrackBoundaries()
{
    BodySimulation& bodySim = BodySimulation::get();
    Boundary* boundary;
    
    base::String boundaryBaseName( "trackBoundary" );
    
    for(int tI=0; tI<mMaxTrackContourCount; ++tI)
    {
        ContourTrackData& trackData = mContourTrackObjects[tI];
        
        if( mContourTrackerProperyMap.contains( trackData.mTrackerId ) == false ) continue;
        
        base::String boundaryName = base::String("%1%2").arg(boundaryBaseName).arg(trackData.mId);
        boundary = bodySim.boundary( boundaryName );
        
        //std::cout << "boundary " << tI << " name " << boundaryName.toStdString() << " mId " << trackData.mId << " active " << trackData.mActive << "\n";
        
        if( boundary == NULL ) continue;
        
        boundary->setActive(trackData.mActive);
        
        if( trackData.mActive == false ) continue;
        
        float boundaryOffset = mContourTrackerProperyMap[trackData.mTrackerId].mBoundaryOffset;
        
        if( boundaryOffset == 0.0 ) bodySim.event().addEvent( new SetBoundaryContourEvent(boundaryName, trackData.mContourData) );
        else bodySim.event().addEvent( new SetBoundaryContourEvent(boundaryName, offsetContour(trackData.mContourData, boundaryOffset) ) );
    }
}

vis2::Arrayf
ContourTrackListener::offsetContour( const vis2::Arrayf& pContour, float pOffset )
{
    ClipperLib::Path path;
    ClipperLib::Paths offsetPaths;
    ClipperLib::ClipperOffset co;
    
    double doubleIntScale = 1000.0;
    double intDoubleScale = 1.0 / doubleIntScale;
    
    int contourVertexCount = pContour.size() / 2;
    
    for(int vI=0, i=0; vI<contourVertexCount; ++vI)
    {
        path << ClipperLib::IntPoint( static_cast<int>( static_cast<double>( pContour.m[i++] ) * doubleIntScale ), static_cast<int>( static_cast<double>( pContour.m[i++] ) * doubleIntScale ) );
    }
    
    co.AddPath(path, ClipperLib::jtSquare, ClipperLib::etClosedPolygon);
    co.Execute(offsetPaths, pOffset * doubleIntScale);
    
    // look for largest offset path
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
    
    if( maxPathIndex < 0 ) return pContour;
    
    ClipperLib::Path& offsetPath = offsetPaths[maxPathIndex];
    
    int vertexCount = offsetPath.size();
    vis2::Arrayf offsetContour(vertexCount * 2);
    
    for(int vI=0, i=0; vI<vertexCount; ++vI)
    {
        ClipperLib::IntPoint& intVertex = offsetPath[vI];
        
        offsetContour.m[i++] = static_cast<float>( static_cast<double>( intVertex.X ) * intDoubleScale );
        offsetContour.m[i++] = static_cast<float>( static_cast<double>( intVertex.Y ) * intDoubleScale );
    }
    
    return offsetContour;
}

