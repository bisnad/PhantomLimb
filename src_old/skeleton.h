/** \file skeleton.h
*/

#ifndef _skeleton_h_
#define _skeleton_h_

#include <iostream>
#include "spring_simulation.h"
#include "neural_simulation.h"
#include "body_simulation.h"

namespace iso
{
    
class SkeletonTrackData;
    
class Skeleton
{
public:
    Skeleton();
    Skeleton( int pId );
    ~Skeleton();
    
    MassPoint3D* getJointPoint( const base::String& pJointName );
    
    void update( const SkeletonTrackData& pSkeletonTrackData );
    
    int mId;
    bool mActive;
    
    // springy part
    MassPoint3D mTorso;
    MassPoint3D mHead;
    MassPoint3D mLeftShoulder;
    MassPoint3D mRightShoulder;
    MassPoint3D mLeftElbow;
    MassPoint3D mRightElbow;
    MassPoint3D mNeck;
    MassPoint3D mLeftHand;
    MassPoint3D mRightHand;
    MassPoint3D mLeftHip;
    MassPoint3D mRightHip;
    MassPoint3D mLeftKnee;
    MassPoint3D mRightKnee;
    MassPoint3D mLeftFoot;
    MassPoint3D mRightFoot;

    DirSpring3D mNeckHead;
    DirSpring3D mTorsoNeck;
    DirSpring3D mTorsoLeftShoulder;
    DirSpring3D mTorsoRightShoulder;
    DirSpring3D mLeftShoulderElbow;
    DirSpring3D mRightShoulderElbow;
    DirSpring3D mLeftElbowHand;
    DirSpring3D mRightElbowHand;
    DirSpring3D mTorsoLeftHip;
    DirSpring3D mTorsoRightHip;
    DirSpring3D mLeftHipKnee;
    DirSpring3D mRightHipKnee;
    DirSpring3D mLeftKneeFoot;
    DirSpring3D mRightKneeFoot;
    
    // neural part
    Neuron mTorsoNeuron;
    Neuron mHeadNeuron;
    Neuron mLeftShoulderNeuron;
    Neuron mRightShoulderNeuron;
    Neuron mLeftElbowNeuron;
    Neuron mRightElbowNeuron;
    Neuron mNeckNeuron;
    Neuron mLeftHandNeuron;
    Neuron mRightHandNeuron;
    Neuron mLeftHipNeuron;
    Neuron mRightHipNeuron;
    Neuron mLeftKneeNeuron;
    Neuron mRightKneeNeuron;
    Neuron mLeftFootNeuron;
    Neuron mRightFootNeuron;
    
    DirSensor mNeckHeadSensor;
    DirSensor mTorsoNeckSensor;
    DirSensor mTorsoLeftShoulderSensor;
    DirSensor mTorsoRightShoulderSensor;
    DirSensor mLeftShoulderElbowSensor;
    DirSensor mRightShoulderElbowSensor;
    DirSensor mLeftElbowHandSensor;
    DirSensor mRightElbowHandSensor;
    DirSensor mTorsoLeftHipSensor;
    DirSensor mTorsoRightHipSensor;
    DirSensor mLeftHipKneeSensor;
    DirSensor mRightHipKneeSensor;
    DirSensor mLeftKneeFootSensor;
    DirSensor mRightKneeFootSensor;
    
    QHash< base::String, MassPoint3D* > mJointNameMap;
};
    
};

#endif
