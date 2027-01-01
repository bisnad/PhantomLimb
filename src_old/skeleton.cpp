/** \file skeleton.cpp
*/

#include "skeleton.h"
#include "iso_skeleton_track_listener.h"

using namespace iso;

Skeleton::Skeleton()
: mId(0)
, mActive(false)
, mTorso( 1.0, vis2::Vector3f(0.5, 0.6, 0.0) )
, mHead( 1.0, vis2::Vector3f(0.5, 0.9, 0.0) )
, mLeftShoulder( 1.0, vis2::Vector3f(0.4, 0.7, 0.0) )
, mRightShoulder( 1.0, vis2::Vector3f(0.6, 0.7, 0.0) )
, mLeftElbow( 1.0, vis2::Vector3f(0.2, 0.7, 0.0) )
, mRightElbow( 1.0, vis2::Vector3f(0.8, 0.7, 0.0) )
, mNeck( 1.0, vis2::Vector3f(0.0, 0.5, 0.7) )
, mLeftHand( 1.0, vis2::Vector3f(0.0, 0.7, 0.0) )
, mRightHand( 1.0, vis2::Vector3f(1.0, 0.7, 0.0) )
, mLeftHip( 1.0, vis2::Vector3f(0.4, 0.5, 0.0) )
, mRightHip( 1.0, vis2::Vector3f(0.6, 0.5, 0.0) )
, mLeftKnee( 1.0, vis2::Vector3f(0.4, 0.25, 0.0) )
, mRightKnee( 1.0, vis2::Vector3f(0.6, 0.25, 0.0) )
, mLeftFoot( 1.0, vis2::Vector3f(0.4, 0.0, 0.0) )
, mRightFoot( 1.0, vis2::Vector3f(0.6, 0.0, 0.0) )
, mNeckHead( &mNeck, &mHead )
, mTorsoNeck( &mTorso, &mHead )
, mTorsoLeftShoulder( &mTorso, &mLeftShoulder )
, mTorsoRightShoulder( &mTorso, &mRightShoulder )
, mLeftShoulderElbow( &mLeftShoulder, &mLeftElbow )
, mRightShoulderElbow( &mRightShoulder, &mRightElbow )
, mLeftElbowHand( &mLeftElbow, &mLeftHand )
, mRightElbowHand( &mRightElbow, &mRightHand )
, mTorsoLeftHip( &mTorso, &mLeftHip )
, mTorsoRightHip( &mTorso, &mRightHip )
, mLeftHipKnee( &mLeftHand, &mLeftKnee )
, mRightHipKnee( &mRightHand, &mRightKnee )
, mLeftKneeFoot( &mLeftKnee, &mLeftFoot )
, mRightKneeFoot( &mRightKnee, &mRightFoot )
, mTorsoNeuron( base::String("Skeleton%1_TorsoNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mHeadNeuron(  base::String("Skeleton%1_HeadNeuron").arg(mId),0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftShoulderNeuron( base::String("Skeleton%1_LeftShoulderNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightShoulderNeuron( base::String("Skeleton%1_RightShoulderNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftElbowNeuron( base::String("Skeleton%1_LeftElbowNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightElbowNeuron( base::String("Skeleton%1_RightElbowNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mNeckNeuron( base::String("Skeleton%1_NeckNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftHandNeuron( base::String("Skeleton%1_LeftHandNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightHandNeuron( base::String("Skeleton%1_RightHandNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftHipNeuron( base::String("Skeleton%1_LeftHipNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightHipNeuron( base::String("Skeleton%1_RightHipNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftKneeNeuron( base::String("Skeleton%1_LeftKneeNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightKneeNeuron( base::String("Skeleton%1_RightKneeNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftFootNeuron( base::String("Skeleton%1_LeftFootNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightFootNeuron( base::String("Skeleton%1_RightFootNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mNeckHeadSensor( base::String("Skeleton%1_NeckHeadDirSensor").arg(mId), &mHeadNeuron, &mNeckHead )
, mTorsoNeckSensor( base::String("Skeleton%1_TorsoNeckDirSensor").arg(mId), &mNeckNeuron, &mTorsoNeck )
, mTorsoLeftShoulderSensor( base::String("Skeleton%1_TorsoLeftShoulderDirSensor").arg(mId), &mLeftShoulderNeuron, & mTorsoLeftShoulder )
, mTorsoRightShoulderSensor( base::String("Skeleton%1_TorsoRightShoulderDirSensor").arg(mId), &mRightShoulderNeuron, & mTorsoRightShoulder )
, mLeftShoulderElbowSensor( base::String("Skeleton%1_LeftShoulderElbowDirSensor").arg(mId), &mLeftElbowNeuron, &mLeftShoulderElbow )
, mRightShoulderElbowSensor( base::String("Skeleton%1_RightShoulderElbowDirSensor").arg(mId), &mRightElbowNeuron, &mRightShoulderElbow )
, mLeftElbowHandSensor( base::String("Skeleton%1_LeftElbowHandDirSensor").arg(mId), &mLeftHandNeuron, &mLeftElbowHand )
, mRightElbowHandSensor( base::String("Skeleton%1_RightElbowHandDirSensor").arg(mId), &mRightHandNeuron, &mRightElbowHand )
, mTorsoLeftHipSensor( base::String("Skeleton%1_TorsoLeftHipDirSensor").arg(mId), &mLeftHipNeuron, &mTorsoLeftHip )
, mTorsoRightHipSensor( base::String("Skeleton%1_TorsoRightHipDirSensor").arg(mId), &mRightHipNeuron, &mTorsoRightHip )
, mLeftHipKneeSensor( base::String("Skeleton%1_LeftHipKneeDirSensor").arg(mId), &mLeftKneeNeuron, &mLeftHipKnee )
, mRightHipKneeSensor( base::String("Skeleton%1_RightHipKneeDirSensor").arg(mId), &mRightKneeNeuron, &mRightHipKnee )
, mLeftKneeFootSensor( base::String("Skeleton%1_LeftKneeFootDirSensor").arg(mId), &mLeftFootNeuron, &mLeftKneeFoot )
, mRightKneeFootSensor( base::String("Skeleton%1_RightKneeFootDirSensor").arg(mId), &mRightFootNeuron, &mRightKneeFoot )
{
    mNeckHeadSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mNeckHeadSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mTorsoNeckSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mTorsoNeckSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mTorsoLeftShoulderSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mTorsoLeftShoulderSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );

    mTorsoRightShoulderSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mTorsoRightShoulderSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mLeftShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mLeftShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mRightShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mRightShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mLeftElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mLeftElbowHandSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mRightElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mRightElbowHandSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mTorsoLeftHipSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mTorsoLeftHipSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
   
    mTorsoRightHipSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mTorsoRightHipSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mLeftHipKneeSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mLeftHipKneeSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mRightHipKneeSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mRightHipKneeSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mLeftKneeFootSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mLeftKneeFootSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    mRightKneeFootSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
    mRightKneeFootSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
    BodySimulation& bodySimulation = BodySimulation::get();
    
    mJointNameMap.insert( "Torso", &mTorso );
    mJointNameMap.insert( "Head", &mHead );
    mJointNameMap.insert( "LeftShoulder", &mLeftShoulder );
    mJointNameMap.insert( "RightShoulder", &mRightShoulder );
    mJointNameMap.insert( "LeftElbow", &mLeftElbow );
    mJointNameMap.insert( "RightElbow", &mRightElbow );
    mJointNameMap.insert( "Neck", &mNeck );
    mJointNameMap.insert( "LeftHand", &mLeftHand );
    mJointNameMap.insert( "RightHand", &mRightHand );
    mJointNameMap.insert( "LeftHip", &mLeftHip );
    mJointNameMap.insert( "RightHip", &mRightHip );
    mJointNameMap.insert( "LeftKnee", &mLeftKnee );
    mJointNameMap.insert( "RightKnee", &mRightKnee );
    mJointNameMap.insert( "LeftFoot", &mLeftFoot );
    mJointNameMap.insert( "RightFoot", &mRightFoot );
}

Skeleton::Skeleton( int pId )
: mId(pId)
, mActive(false)
, mTorso( 1.0, vis2::Vector3f(0.5, 0.6, 0.0) )
, mHead( 1.0, vis2::Vector3f(0.5, 0.9, 0.0) )
, mLeftShoulder( 1.0, vis2::Vector3f(0.4, 0.7, 0.0) )
, mRightShoulder( 1.0, vis2::Vector3f(0.6, 0.7, 0.0) )
, mLeftElbow( 1.0, vis2::Vector3f(0.2, 0.7, 0.0) )
, mRightElbow( 1.0, vis2::Vector3f(0.8, 0.7, 0.0) )
, mNeck( 1.0, vis2::Vector3f(0.0, 0.5, 0.7) )
, mLeftHand( 1.0, vis2::Vector3f(0.0, 0.7, 0.0) )
, mRightHand( 1.0, vis2::Vector3f(1.0, 0.7, 0.0) )
, mLeftHip( 1.0, vis2::Vector3f(0.4, 0.5, 0.0) )
, mRightHip( 1.0, vis2::Vector3f(0.6, 0.5, 0.0) )
, mLeftKnee( 1.0, vis2::Vector3f(0.4, 0.25, 0.0) )
, mRightKnee( 1.0, vis2::Vector3f(0.6, 0.25, 0.0) )
, mLeftFoot( 1.0, vis2::Vector3f(0.4, 0.0, 0.0) )
, mRightFoot( 1.0, vis2::Vector3f(0.6, 0.0, 0.0) )
, mNeckHead( &mNeck, &mHead )
, mTorsoNeck( &mTorso, &mHead )
, mTorsoLeftShoulder( &mTorso, &mLeftShoulder )
, mTorsoRightShoulder( &mTorso, &mRightShoulder )
, mLeftShoulderElbow( &mLeftShoulder, &mLeftElbow )
, mRightShoulderElbow( &mRightShoulder, &mRightElbow )
, mLeftElbowHand( &mLeftElbow, &mLeftHand )
, mRightElbowHand( &mRightElbow, &mRightHand )
, mTorsoLeftHip( &mTorso, &mLeftHip )
, mTorsoRightHip( &mTorso, &mRightHip )
, mLeftHipKnee( &mLeftHand, &mLeftKnee )
, mRightHipKnee( &mRightHand, &mRightKnee )
, mLeftKneeFoot( &mLeftKnee, &mLeftFoot )
, mRightKneeFoot( &mRightKnee, &mRightFoot )
, mTorsoNeuron( base::String("Skeleton%1_TorsoNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mHeadNeuron(  base::String("Skeleton%1_HeadNeuron").arg(mId),0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftShoulderNeuron( base::String("Skeleton%1_LeftShoulderNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightShoulderNeuron( base::String("Skeleton%1_RightShoulderNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftElbowNeuron( base::String("Skeleton%1_LeftElbowNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightElbowNeuron( base::String("Skeleton%1_RightElbowNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mNeckNeuron( base::String("Skeleton%1_NeckNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftHandNeuron( base::String("Skeleton%1_LeftHandNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightHandNeuron( base::String("Skeleton%1_RightHandNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftHipNeuron( base::String("Skeleton%1_LeftHipNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightHipNeuron( base::String("Skeleton%1_RightHipNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftKneeNeuron( base::String("Skeleton%1_LeftKneeNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightKneeNeuron( base::String("Skeleton%1_RightKneeNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mLeftFootNeuron( base::String("Skeleton%1_LeftFootNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mRightFootNeuron( base::String("Skeleton%1_RightFootNeuron").arg(mId), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0 )
, mNeckHeadSensor( base::String("Skeleton%1_NeckHeadDirSensor").arg(mId), &mHeadNeuron, &mNeckHead )
, mTorsoNeckSensor( base::String("Skeleton%1_TorsoNeckDirSensor").arg(mId), &mNeckNeuron, &mTorsoNeck )
, mTorsoLeftShoulderSensor( base::String("Skeleton%1_TorsoLeftShoulderDirSensor").arg(mId), &mLeftShoulderNeuron, & mTorsoLeftShoulder )
, mTorsoRightShoulderSensor( base::String("Skeleton%1_TorsoRightShoulderDirSensor").arg(mId), &mRightShoulderNeuron, & mTorsoRightShoulder )
, mLeftShoulderElbowSensor( base::String("Skeleton%1_LeftShoulderElbowDirSensor").arg(mId), &mLeftElbowNeuron, &mLeftShoulderElbow )
, mRightShoulderElbowSensor( base::String("Skeleton%1_RightShoulderElbowDirSensor").arg(mId), &mRightElbowNeuron, &mRightShoulderElbow )
, mLeftElbowHandSensor( base::String("Skeleton%1_LeftElbowHandDirSensor").arg(mId), &mLeftHandNeuron, &mLeftElbowHand )
, mRightElbowHandSensor( base::String("Skeleton%1_RightElbowHandDirSensor").arg(mId), &mRightHandNeuron, &mRightElbowHand )
, mTorsoLeftHipSensor( base::String("Skeleton%1_TorsoLeftHipDirSensor").arg(mId), &mLeftHipNeuron, &mTorsoLeftHip )
, mTorsoRightHipSensor( base::String("Skeleton%1_TorsoRightHipDirSensor").arg(mId), &mRightHipNeuron, &mTorsoRightHip )
, mLeftHipKneeSensor( base::String("Skeleton%1_LeftHipKneeDirSensor").arg(mId), &mLeftKneeNeuron, &mLeftHipKnee )
, mRightHipKneeSensor( base::String("Skeleton%1_RightHipKneeDirSensor").arg(mId), &mRightKneeNeuron, &mRightHipKnee )
, mLeftKneeFootSensor( base::String("Skeleton%1_LeftKneeFootDirSensor").arg(mId), &mLeftFootNeuron, &mLeftKneeFoot )
, mRightKneeFootSensor( base::String("Skeleton%1_RightKneeFootDirSensor").arg(mId), &mRightFootNeuron, &mRightKneeFoot )
{
//    mNeckHeadSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mNeckHeadSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mTorsoNeckSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mTorsoNeckSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mTorsoLeftShoulderSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mTorsoLeftShoulderSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mTorsoRightShoulderSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mTorsoRightShoulderSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mLeftShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mLeftShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mRightShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mRightShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mLeftElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mLeftElbowHandSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mRightElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mRightElbowHandSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mTorsoLeftHipSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mTorsoLeftHipSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mTorsoRightHipSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mTorsoRightHipSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mLeftHipKneeSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mLeftHipKneeSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mRightHipKneeSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mRightHipKneeSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mLeftKneeFootSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mLeftKneeFootSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
//    
//    mRightKneeFootSensor.setMinDirection( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
//    mRightKneeFootSensor.setMaxDirection( vis2::Vector3f( 2.0, 0.0, 0.0 ) );
    
//    mNeckHeadSensor.setMinDirection( vis2::Vector3f( 0.30995, 0, -0.224673 ) );
//    mNeckHeadSensor.setMaxDirection( vis2::Vector3f( 1.48123, 0.999604, 0.180472 ) );
//    mTorsoNeckSensor.setMinDirection( vis2::Vector3f( 0.601006, 0, -0.239858 ) );
//    mTorsoNeckSensor.setMaxDirection( vis2::Vector3f( 1.40909, 0.999621, 0.139646 ) );
//    mTorsoLeftShoulderSensor.setMinDirection( vis2::Vector3f( 0.000669003, -0.606399, -0.235958 ) );
//    mTorsoLeftShoulderSensor.setMaxDirection( vis2::Vector3f( 1.0, 0.990888, 0.272718 ) );
//    mTorsoRightShoulderSensor.setMinDirection( vis2::Vector3f( 0.322469, 0, -0.125496 ) );
//    mTorsoRightShoulderSensor.setMaxDirection( vis2::Vector3f( 1.90028, 0.999455, 0.452944 ) );
//    mLeftShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.000773847, -0.9998, -0.713632 ) );
//    mLeftShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 1.92172, 0.133516, 0.446871 ) );
//    mRightShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.000258863, -0.686533, -0.717883 ) );
//    mRightShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 1.99998, 0.999656, 0.351978 ) );
//    mLeftElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, -0.999715, -0.965246 ) );
//    mLeftElbowHandSensor.setMaxDirection( vis2::Vector3f( 1.93525, 0.99546, 0.109301 ) );
//    mRightElbowHandSensor.setMinDirection( vis2::Vector3f( 2.563e-06, -0.997289, -0.978174 ) );
//    mRightElbowHandSensor.setMaxDirection( vis2::Vector3f( 1.98412, 0.999795, 0.773087 ) );
//    mTorsoLeftHipSensor.setMinDirection( vis2::Vector3f( 0.240651, -0.986786, -0.524905 ) );
//    mTorsoLeftHipSensor.setMaxDirection( vis2::Vector3f( 1.84509, 0, 0.194481 ) );
//    mTorsoRightHipSensor.setMinDirection( vis2::Vector3f( 0.957477, -0.999489, -0.355633 ) );
//    mTorsoRightHipSensor.setMaxDirection( vis2::Vector3f( 1.99944, 0.395625, 0.285122 ) );
//    mLeftHipKneeSensor.setMinDirection( vis2::Vector3f( 8.17776e-05, -0.995276, -0.638848 ) );
//    mLeftHipKneeSensor.setMaxDirection( vis2::Vector3f( 1.99995, 0.999966, 0.322852 ) );
//    mRightHipKneeSensor.setMinDirection( vis2::Vector3f( 3.58224e-05, -0.999856, -0.568259 ) );
//    mRightHipKneeSensor.setMaxDirection( vis2::Vector3f( 1.99963, 0.995785, 0.293402 ) );
//    mLeftKneeFootSensor.setMinDirection( vis2::Vector3f( 3.52859e-05, -0.996823, -0.152391 ) );
//    mLeftKneeFootSensor.setMaxDirection( vis2::Vector3f( 1.88022, 0.999864, 0.971612 ) );
//    mRightKneeFootSensor.setMinDirection( vis2::Vector3f( 1.2517e-06, -0.940778, -0.399983 ) );
//    mRightKneeFootSensor.setMaxDirection( vis2::Vector3f( 1.38377, 0.998252, 0.51394 ) );
    
    mNeckHeadSensor.setMinDirection( vis2::Vector3f( 0.30995, 0, 0.0 ) );
    mNeckHeadSensor.setMaxDirection( vis2::Vector3f( 1.48123, 0.999604, 0.0 ) );
    mTorsoNeckSensor.setMinDirection( vis2::Vector3f( 0.601006, 0, 0.0 ) );
    mTorsoNeckSensor.setMaxDirection( vis2::Vector3f( 1.40909, 0.999621, 0.0 ) );
    mTorsoLeftShoulderSensor.setMinDirection( vis2::Vector3f( 0.000669003, -0.606399, 0.0 ) );
    mTorsoLeftShoulderSensor.setMaxDirection( vis2::Vector3f( 1.0, 0.990888, 0.0 ) );
    mTorsoRightShoulderSensor.setMinDirection( vis2::Vector3f( 0.322469, 0, 0.0 ) );
    mTorsoRightShoulderSensor.setMaxDirection( vis2::Vector3f( 1.90028, 0.999455, 0.0 ) );
    mLeftShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.000773847, -0.9998, 0.0 ) );
    mLeftShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 1.92172, 0.133516, 0.0 ) );
    mRightShoulderElbowSensor.setMinDirection( vis2::Vector3f( 0.000258863, -0.686533, 0.0 ) );
    mRightShoulderElbowSensor.setMaxDirection( vis2::Vector3f( 1.99998, 0.999656, 0.0 ) );
    mLeftElbowHandSensor.setMinDirection( vis2::Vector3f( 0.0, -0.999715, 0.0 ) );
    mLeftElbowHandSensor.setMaxDirection( vis2::Vector3f( 1.93525, 0.99546, 0.0 ) );
    mRightElbowHandSensor.setMinDirection( vis2::Vector3f( 2.563e-06, -0.997289, 0.0 ) );
    mRightElbowHandSensor.setMaxDirection( vis2::Vector3f( 1.98412, 0.999795, 0.0 ) );
    mTorsoLeftHipSensor.setMinDirection( vis2::Vector3f( 0.240651, -0.986786, 0.0 ) );
    mTorsoLeftHipSensor.setMaxDirection( vis2::Vector3f( 1.84509, 0, 0.0 ) );
    mTorsoRightHipSensor.setMinDirection( vis2::Vector3f( 0.957477, -0.999489, 0.0 ) );
    mTorsoRightHipSensor.setMaxDirection( vis2::Vector3f( 1.99944, 0.395625, 0.0 ) );
    mLeftHipKneeSensor.setMinDirection( vis2::Vector3f( 8.17776e-05, -0.995276, 0.0 ) );
    mLeftHipKneeSensor.setMaxDirection( vis2::Vector3f( 1.99995, 0.999966, 0.0 ) );
    mRightHipKneeSensor.setMinDirection( vis2::Vector3f( 3.58224e-05, -0.999856, 0.0 ) );
    mRightHipKneeSensor.setMaxDirection( vis2::Vector3f( 1.99963, 0.995785, 0.0 ) );
    mLeftKneeFootSensor.setMinDirection( vis2::Vector3f( 3.52859e-05, -0.996823, 0.0 ) );
    mLeftKneeFootSensor.setMaxDirection( vis2::Vector3f( 1.88022, 0.999864, 0.0 ) );
    mRightKneeFootSensor.setMinDirection( vis2::Vector3f( 1.2517e-06, -0.940778, 0.0 ) );
    mRightKneeFootSensor.setMaxDirection( vis2::Vector3f( 1.38377, 0.998252, 0.0 ) );

    
    BodySimulation& bodySimulation = BodySimulation::get();
    
    mJointNameMap.insert( "Torso", &mTorso );
    mJointNameMap.insert( "Head", &mHead );
    mJointNameMap.insert( "LeftShoulder", &mLeftShoulder );
    mJointNameMap.insert( "RightShoulder", &mRightShoulder );
    mJointNameMap.insert( "LeftElbow", &mLeftElbow );
    mJointNameMap.insert( "RightElbow", &mRightElbow );
    mJointNameMap.insert( "Neck", &mNeck );
    mJointNameMap.insert( "LeftHand", &mLeftHand );
    mJointNameMap.insert( "RightHand", &mRightHand );
    mJointNameMap.insert( "LeftHip", &mLeftHip );
    mJointNameMap.insert( "RightHip", &mRightHip );
    mJointNameMap.insert( "LeftKnee", &mLeftKnee );
    mJointNameMap.insert( "RightKnee", &mRightKnee );
    mJointNameMap.insert( "LeftFoot", &mLeftFoot );
    mJointNameMap.insert( "RightFoot", &mRightFoot );
}

Skeleton::~Skeleton()
{}

MassPoint3D*
Skeleton::getJointPoint( const base::String& pJointName )
{
    if( mJointNameMap.contains( pJointName ) ) return mJointNameMap.value(pJointName);
    return NULL;
}

void
Skeleton::update( const SkeletonTrackData& pSkeletonTrackData )
{
    //std::cout << "Skeleton::update( " << pSkeletonTrackData.mId << " active " << pSkeletonTrackData.mValid << " )\n";
    
    if( mId != pSkeletonTrackData.mId ) return;
    
    //mId = pSkeletonTrackData.mId;
    mActive = pSkeletonTrackData.mValid;
    
    //if(mId == 0) std::cout << "mActive " << mActive << "\n";
    
    if( mActive == false ) return;
    
    mTorso.setPosition(pSkeletonTrackData.mTorso);
    mHead.setPosition(pSkeletonTrackData.mHead);
    mLeftShoulder.setPosition(pSkeletonTrackData.mLeftShoulder);
    mRightShoulder.setPosition(pSkeletonTrackData.mRightShoulder);
    mLeftElbow.setPosition(pSkeletonTrackData.mLeftElbow);
    mRightElbow.setPosition(pSkeletonTrackData.mRightElbow);
    mNeck.setPosition(pSkeletonTrackData.mNeck);
    mLeftHand.setPosition(pSkeletonTrackData.mLeftHand);
    mRightHand.setPosition(pSkeletonTrackData.mRightHand);
    mLeftHip.setPosition(pSkeletonTrackData.mLeftHip);
    mRightHip.setPosition(pSkeletonTrackData.mRightHip);
    mLeftKnee.setPosition(pSkeletonTrackData.mLeftKnee);
    mRightKnee.setPosition(pSkeletonTrackData.mRightKnee);
    mLeftFoot.setPosition(pSkeletonTrackData.mLeftFoot);
    mRightFoot.setPosition(pSkeletonTrackData.mRightFoot);
    
    mNeckHead.update();
    mNeckHead.update();
    mTorsoNeck.update();
    mTorsoNeck.update();
    mTorsoLeftShoulder.update();
    mTorsoLeftShoulder.update();
    mTorsoRightShoulder.update();
    mTorsoRightShoulder.update();
    mLeftShoulderElbow.update();
    mLeftShoulderElbow.update();
    mRightShoulderElbow.update();
    mRightShoulderElbow.update();
    mLeftElbowHand.update();
    mLeftElbowHand.update();
    mRightElbowHand.update();
    mRightElbowHand.update();
    mTorsoLeftHip.update();
    mTorsoLeftHip.update();
    mTorsoRightHip.update();
    mTorsoRightHip.update();
    mLeftHipKnee.update();
    mLeftHipKnee.update();
    mRightHipKnee.update();
    mRightHipKnee.update();
    mLeftKneeFoot.update();
    mLeftKneeFoot.update();
    mRightKneeFoot.update();
    mRightKneeFoot.update();
   
//    std::cout << "Skeleton " << mId << " mTorsoNeuron " << mTorsoNeuron.name().toStdString() << " activity " << mTorsoNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mHeadNeuron " << mHeadNeuron.name().toStdString() << " activity " << mHeadNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftShoulderNeuron " << mLeftShoulderNeuron.name().toStdString() << " activity " << mLeftShoulderNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightShoulderNeuron " << mRightShoulderNeuron.name().toStdString() << " activity " << mRightShoulderNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftElbowNeuron " << mLeftElbowNeuron.name().toStdString() << " activity " << mLeftElbowNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightElbowNeuron " << mRightElbowNeuron.name().toStdString() << " activity " << mRightElbowNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mNeckNeuron " << mNeckNeuron.name().toStdString() << " activity " << mNeckNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftHandNeuron " << mLeftHandNeuron.name().toStdString() << " activity " << mLeftHandNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightHandNeuron " << mRightHandNeuron.name().toStdString() << " activity " << mRightHandNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftHipNeuron " << mLeftHipNeuron.name().toStdString() << " activity " << mLeftHipNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightHipNeuron " << mRightHipNeuron.name().toStdString() << " activity " << mRightHipNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftKneeNeuron " << mLeftKneeNeuron.name().toStdString() << " activity " << mLeftKneeNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightKneeNeuron " << mRightKneeNeuron.name().toStdString() << " activity " << mRightKneeNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mLeftFootNeuron " << mLeftFootNeuron.name().toStdString() << " activity " << mLeftFootNeuron.activity() << "\n";
//    std::cout << "Skeleton " << mId << " mRightFootNeuron " << mRightFootNeuron.name().toStdString() << " activity " << mRightFootNeuron.activity() << "\n";
}
