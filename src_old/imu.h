/** \file imu.h
*/

#ifndef _imu_h_
#define _imu_h_

#include <iostream>
#include <iso_data/iso_data_singleton.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include "neural_simulation.h"

namespace iso
{

class IMUTrackData;
    
class IMU
{
public:
    IMU();
    IMU( int pId );
    ~IMU();
    
    int id() const;
    bool active() const;
    
    void setActive( bool pActive );
    
    void update( const IMUTrackData& pTrackData );
    
protected:
    int mId;
    bool mActive;
    
    vis2::Vector3f mOrientation;
    vis2::Vector3f mAcceleration;
    vis2::Vector3f mGyroscope;
    
    Neuron mOXP_Neuron;
    Neuron mOXN_Neuron;
    Neuron mOYP_Neuron;
    Neuron mOYN_Neuron;
    Neuron mOZP_Neuron;
    Neuron mOZN_Neuron;
    Neuron mAXP_Neuron;
    Neuron mAXN_Neuron;
    Neuron mAYP_Neuron;
    Neuron mAYN_Neuron;
    Neuron mAZP_Neuron;
    Neuron mAZN_Neuron;
    Neuron mGXP_Neuron;
    Neuron mGXN_Neuron;
    Neuron mGYP_Neuron;
    Neuron mGYN_Neuron;
    Neuron mGZP_Neuron;
    Neuron mGZN_Neuron;
};

class IMUManager : public data::Singleton<IMUManager>
{
public:
    friend class IMU;
    
    IMUManager();
    ~IMUManager();
    
    void addIMUs( int pIMUCount );
    void removeIMUs( int pIMUCount );
    
    void update( const IMUTrackData& pTrackData );
    
protected:
    QVector<IMU*> mIMUs;
    
    void addIMU( IMU* pIMU );
    void removeIMU( IMU* pIMU );
};
    
};

#endif
