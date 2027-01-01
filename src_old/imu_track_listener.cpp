//
//  imu_track_listener.cpp
//  Plant
//
//  Created by Daniel Bisig on 6/21/14.
//
//

#include "imu_track_listener.h"
#include "imu.h"

using namespace iso;

#pragma mark IMUTrackData Implementation

IMUTrackData::IMUTrackData()
: mId(-1)
, mOrientation(0.0, 0.0, 0.0)
, mAcceleration(0.0, 0.0, 0.0)
, mGyroscope(0.0, 0.0, 0.0)
{}

IMUTrackData::IMUTrackData( const IMUTrackData& pTrackData )
: mId(pTrackData.mId)
, mOrientation(pTrackData.mOrientation)
, mAcceleration(pTrackData.mAcceleration)
, mGyroscope(pTrackData.mGyroscope)
{}

IMUTrackData::~IMUTrackData()
{}

const IMUTrackData&
IMUTrackData::operator= ( const IMUTrackData& pTrackData )
{
    mId = pTrackData.mId;
    mOrientation = pTrackData.mOrientation;
    mAcceleration = pTrackData.mAcceleration;
    mGyroscope = pTrackData.mGyroscope;
    
    return *this;
}

#pragma mark IMUTrackListener Implementation

IMUTrackListener::IMUTrackListener()
{}

IMUTrackListener::~IMUTrackListener()
{}

void
IMUTrackListener::notify(const com::Message& pMessage)
{
    //std::cout << "IMUTrackListener::notify(const com::Message& pMessage)\n";
    
    try
    {
        const QVector< com::MessageValueGroup* >& valueGroups = pMessage.valueGroups();
        unsigned int valueGroupCount = valueGroups.size();
        base::String address;
        
        //std::cout << "valueGroupCount " << valueGroupCount << "\n";
        
        if( valueGroupCount < 2 ) return;
        
        base::String addressString = base::String( valueGroups[0]->values<char>() );
        
        if( addressString.startsWith("/IMU" ) == false ) return;
        
        //std::cout << "addressString " << addressString.toStdString() << "\n";
        
        //std::cout << "valid " << static_cast<bool>(valueGroups[1]->values<int>()[0]) << "\n";
        
        int imuId = addressString.remove("/IMU").toInt();
        
        //        std::cout << "miniBeeId " << miniBeeId << "\n";
        //        std::cout << "valueGroupCount " << valueGroupCount << "\n";
        
        if( valueGroupCount != 2 || valueGroups[1]->valueCount() != 9 ) return;
        
        const float* imuData = valueGroups[1]->values<float>();
        
        mTrackData.mId = imuId;
        mTrackData.mOrientation = vis2::Vector3f( &( imuData[0] ) );
        mTrackData.mAcceleration = vis2::Vector3f( &( imuData[3] ) );
        mTrackData.mGyroscope = vis2::Vector3f( &( imuData[6] ) );
        
        //std::cout << "imu " << mTrackData.mId  << " orient " << mTrackData.mOrientation << " accel " << mTrackData.mAcceleration << " gyro " << mTrackData.mGyroscope << "\n";
        
        updateIMU();
    }
    catch( com::ComException& e )
    {
        std::cout << e << "\n";
    }
}

void
IMUTrackListener::updateIMU()
{
    IMUManager::get().update( mTrackData );
}

