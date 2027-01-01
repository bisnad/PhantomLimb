/** \file imu.cpp
*/

#include "imu.h"
#include "imu_track_listener.h"

using namespace iso;


IMU::IMU()
{}

IMU::IMU( int pId )
: mId( pId )
, mActive( true )
, mOXP_Neuron( base::String("IMUNeuronOXP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mOXN_Neuron( base::String("IMUNeuronOXN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mOYP_Neuron( base::String("IMUNeuronOYP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mOYN_Neuron( base::String("IMUNeuronOYN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mOZP_Neuron( base::String("IMUNeuronOZP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mOZN_Neuron( base::String("IMUNeuronOZN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAXP_Neuron( base::String("IMUNeuronAXP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAXN_Neuron( base::String("IMUNeuronAXN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAYP_Neuron( base::String("IMUNeuronAYP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAYN_Neuron( base::String("IMUNeuronAYN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAZP_Neuron( base::String("IMUNeuronAZP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mAZN_Neuron( base::String("IMUNeuronAZN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGXP_Neuron( base::String("IMUNeuronGXP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGXN_Neuron( base::String("IMUNeuronGXN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGYP_Neuron( base::String("IMUNeuronGYP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGYN_Neuron( base::String("IMUNeuronGYN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGZP_Neuron( base::String("IMUNeuronGZP%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mGZN_Neuron( base::String("IMUNeuronGZN%1").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
{    
    IMUManager::get().addIMU(this);
}

IMU::~IMU()
{
    IMUManager::get().removeIMU(this);
}

int
IMU::id() const
{
    return mId;
}

bool
IMU::active() const
{
    return mActive;
}

void
IMU::setActive( bool pActive )
{
    mActive = pActive;
}

void
IMU::update( const IMUTrackData& pTrackData )
{
    //std::cout << "IMU::update mId " << mId << " pId " << pTrackData.mId << "\n";
    
    if( mId != pTrackData.mId ) return;
    if( mActive == false ) return;
    
    mOrientation = pTrackData.mOrientation;
    mAcceleration = pTrackData.mAcceleration;
    mGyroscope = pTrackData.mGyroscope;
    
    if( isnan( mOrientation.x ) == false )
    {
        if( mOrientation.x > 0.0 ) mOXP_Neuron.setActivity(mOrientation.x);
        else mOXP_Neuron.setActivity(0.0);
        if( mOrientation.x < 0.0 ) mOXN_Neuron.setActivity(mOrientation.x * -1.0);
        else mOXN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mOrientation.y ) == false )
    {
        if( mOrientation.y > 0.0 ) mOYP_Neuron.setActivity(mOrientation.y);
        else mOYP_Neuron.setActivity(0.0);
        if( mOrientation.y < 0.0 ) mOYN_Neuron.setActivity(mOrientation.y * -1.0);
        else mOYN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mOrientation.z ) == false )
    {
        if( mOrientation.z > 0.0 ) mOZP_Neuron.setActivity(mOrientation.z);
        else mOZP_Neuron.setActivity(0.0);
        if( mOrientation.z < 0.0 ) mOZN_Neuron.setActivity(mOrientation.z * -1.0);
        else mOZN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mAcceleration.x ) == false )
    {
        if( mAcceleration.x > 0.0 ) mAXP_Neuron.setActivity(mAcceleration.x);
        else mAXP_Neuron.setActivity(0.0);
        if( mAcceleration.x < 0.0 ) mAXN_Neuron.setActivity(mAcceleration.x * -1.0);
        else mAXN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mAcceleration.y ) == false )
    {
        if( mAcceleration.y > 0.0 ) mAYP_Neuron.setActivity(mAcceleration.y);
        else mAYP_Neuron.setActivity(0.0);
        if( mAcceleration.y < 0.0 ) mAYN_Neuron.setActivity(mAcceleration.y * -1.0);
        else mAYN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mAcceleration.z ) == false )
    {
        if( mAcceleration.z > 0.0 ) mAZP_Neuron.setActivity(mAcceleration.z);
        else mAZP_Neuron.setActivity(0.0);
        if( mAcceleration.z < 0.0 ) mAZN_Neuron.setActivity(mAcceleration.z * -1.0);
        else mAZN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mGyroscope.x ) == false )
    {
        if( mGyroscope.x > 0.0 ) mGXP_Neuron.setActivity(mGyroscope.x);
        else mGXP_Neuron.setActivity(0.0);
        if( mGyroscope.x < 0.0 ) mGXN_Neuron.setActivity(mGyroscope.x * -1.0);
        else mGXN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mGyroscope.y ) == false )
    {
        if( mGyroscope.y > 0.0 ) mGYP_Neuron.setActivity(mGyroscope.y);
        else mGYP_Neuron.setActivity(0.0);
        if( mGyroscope.y < 0.0 ) mGYN_Neuron.setActivity(mGyroscope.y * -1.0);
        else mGYN_Neuron.setActivity(0.0);
    }
    
    if( isnan( mGyroscope.z ) == false )
    {
        if( mGyroscope.z > 0.0 ) mGZP_Neuron.setActivity(mGyroscope.z);
        else mGZP_Neuron.setActivity(0.0);
        if( mGyroscope.z < 0.0 ) mGZN_Neuron.setActivity(mGyroscope.z * -1.0);
        else mGZN_Neuron.setActivity(0.0);
    }
}


IMUManager::IMUManager()
{}

IMUManager::~IMUManager()
{
    while( mIMUs.size() > 0 ) delete mIMUs[0];
}
    
void
IMUManager::addIMUs( int pIMUCount )
{
    for(int i=0; i<pIMUCount; ++i)
    {
        IMU* imu = new IMU( mIMUs.size() + 1 );
    }
}

void
IMUManager::removeIMUs( int pIMUCount )
{
    for(int i=0; i<pIMUCount && mIMUs.size() > 0; ++i)
    {
        delete mIMUs[ mIMUs.size() - 1 ];
    }
}

void
IMUManager::addIMU( IMU* pIMU )
{
    if( mIMUs.contains( pIMU ) == false ) mIMUs.append( pIMU );
}

void
IMUManager::removeIMU( IMU* pIMU )
{
    if( mIMUs.contains( pIMU ) == true ) mIMUs.remove( mIMUs.indexOf( pIMU ) );
}

void
IMUManager::update( const IMUTrackData& pTrackData )
{
    //std::cout << "IMUManager::update " << pTrackData.mId << "\n";
    
    if( pTrackData.mId > mIMUs.size() ) return;

    mIMUs[ pTrackData.mId - 1 ]->update(pTrackData);
}

