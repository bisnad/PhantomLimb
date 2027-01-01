/** \file imu_track_listener.h
*/

#ifndef _imu_track_listener_h_
#define _imu_track_listener_h_

#include <iostream>
#include <iso_com/iso_com_includes.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <QVector>

namespace iso
{
    
#pragma mark IMUTrackData Definition
    
class IMUTrackData
{
public:
    IMUTrackData();
    IMUTrackData( const IMUTrackData& pTrackData );
    ~IMUTrackData();
    
    const IMUTrackData& operator= ( const IMUTrackData& pTrackData );
    
    int mId;
    vis2::Vector3f mOrientation;
    vis2::Vector3f mAcceleration;
    vis2::Vector3f mGyroscope;
};
    
#pragma mark IMUTrackListener Definition
    
    class IMUTrackListener : public com::MessageListener
    {
    public:
        IMUTrackListener();
        ~IMUTrackListener();
        
        void notify(const com::Message& pMessage);
        
    protected:
        void updateIMU();
        
        IMUTrackData mTrackData;
        
    };
    
};

#endif 
