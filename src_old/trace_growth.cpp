/** \file trace_growth.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 4/27/14.
//
*/

#include "trace_growth.h"
#include "body_simulation.h"
#include "math_tools.h"
#include "body_segment.h"
#include "add_body_segment_event.h"
#include "extend_body_segment_event.h"
#include "create_neuron_event.h"
#include "create_dir_motor_event.h"
#include "skeleton.h"

using namespace iso;

#pragma mark TraceGrowthControl implementation

TraceGrowthControl::TraceGrowthControl()
{}

TraceGrowthControl::TraceGrowthControl( const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pMaxGrowthCount )
: mBodySegmentName( pBodySegmentName )
, mGrowthMinDistance( pGrowthMinDistance )
, mGrowthMaxDistance( pGrowthMaxDistance )
, mGrowthWidth( pGrowthWidth )
, mGrowthDuration( pGrowthDuration )
, mGrowthInterval( pGrowthInterval )
, mGrowthMaxCount( pMaxGrowthCount )
, mGrowthCount( 0 )
, mPrevousGrowthTime(0.0)
, mNextGrowthTime(0.0)
, mActive( false )
, mTargetUpdated( false )
, mNewSegmentStarted( false )
, mTargetDirectionMode( false )
{}

TraceGrowthControl::TraceGrowthControl( const TraceGrowthControl& pTraceGrowthControl )
: mBodySegmentName( pTraceGrowthControl.mBodySegmentName )
, mGrowthMinDistance( pTraceGrowthControl.mGrowthMinDistance )
, mGrowthMaxDistance( pTraceGrowthControl.mGrowthMaxDistance )
, mGrowthWidth( pTraceGrowthControl.mGrowthWidth )
, mGrowthDuration( pTraceGrowthControl.mGrowthDuration )
, mGrowthInterval( pTraceGrowthControl.mGrowthInterval )
, mGrowthMaxCount( pTraceGrowthControl.mGrowthMaxCount )
, mGrowthCount( pTraceGrowthControl.mGrowthCount )
, mPrevousGrowthTime( pTraceGrowthControl.mPrevousGrowthTime )
, mNextGrowthTime( pTraceGrowthControl.mNextGrowthTime )
, mActive( pTraceGrowthControl.mActive )
, mTargetUpdated( pTraceGrowthControl.mTargetUpdated )
, mNewSegmentStarted( pTraceGrowthControl.mNewSegmentStarted )
, mTargetDirectionMode( pTraceGrowthControl.mTargetDirectionMode )
{}

TraceGrowthControl::~TraceGrowthControl()
{}

const TraceGrowthControl&
TraceGrowthControl::operator=( const TraceGrowthControl& pTraceGrowthControl )
{
    mBodySegmentName = pTraceGrowthControl.mBodySegmentName;
    mGrowthMinDistance = pTraceGrowthControl.mGrowthMinDistance;
    mGrowthMaxDistance = pTraceGrowthControl.mGrowthMaxDistance;
    mGrowthWidth = pTraceGrowthControl.mGrowthWidth;
    mGrowthDuration = pTraceGrowthControl.mGrowthDuration;
    mGrowthInterval = pTraceGrowthControl.mGrowthInterval;
    mGrowthMaxCount = pTraceGrowthControl.mGrowthMaxCount;
    mGrowthCount = pTraceGrowthControl.mGrowthCount;
    mPrevousGrowthTime = pTraceGrowthControl.mPrevousGrowthTime;
    mNextGrowthTime = pTraceGrowthControl.mNextGrowthTime;
    mActive = pTraceGrowthControl.mActive;
    mTargetUpdated = pTraceGrowthControl.mTargetUpdated;
    mNewSegmentStarted = pTraceGrowthControl.mNewSegmentStarted;
    mTargetDirectionMode = pTraceGrowthControl.mTargetDirectionMode;
    
    return *this;
}

const base::String&
TraceGrowthControl::bodySegmentName() const
{
    return mBodySegmentName;
}

bool
TraceGrowthControl::active() const
{
    return mActive;
}

bool
TraceGrowthControl::growing() const
{
    double currentTime = base::Tools::get().milisecs();
    if( currentTime < mNextGrowthTime ) return true;
    return false;
}

bool
TraceGrowthControl::finished() const
{
    if( mGrowthMaxCount > 0 &&  mGrowthCount >= mGrowthMaxCount ) return true;
    return false;
}

void
TraceGrowthControl::setActive( bool pActive )
{
    mActive = pActive;
}

void
TraceGrowthControl::setGrowthMaxCount( int pGrowthMaxCount )
{
    mGrowthMaxCount = pGrowthMaxCount;
}

void
TraceGrowthControl::setGrowthMinDistance( float pGrowthMinDistance )
{
    mGrowthMinDistance = pGrowthMinDistance;
}

void
TraceGrowthControl::setGrowthMaxDistance( float pGrowthMaxDistance )
{
    mGrowthMaxDistance = pGrowthMaxDistance;
}

void
TraceGrowthControl::setGrowthWidth( float pGrowthWidth )
{
    mGrowthWidth = pGrowthWidth;
}

void
TraceGrowthControl::setGrowthDuration( double pGrowthDuration )
{
    mGrowthDuration = pGrowthDuration;
}

void
TraceGrowthControl::setGrowthInterval( double pGrowthInterval )
{
    mGrowthInterval = pGrowthInterval;
}

void
TraceGrowthControl::setGrowthTargetPosition( const vis2::Vector3f& pGrowthTargetPosition )
{
    mGrowthTargetPosition = pGrowthTargetPosition;
    mTargetDirectionMode = false;
    mTargetUpdated = true;
    
    //std::cout << "this " << this << " setGrowthTargetPosition " << mGrowthTargetPosition << "\n";
}

void
TraceGrowthControl::setGrowthTargetDirection( const vis2::Vector3f& pGrowthTargetDirection )
{
    mGrowthTargetDirection = pGrowthTargetDirection;
    mTargetDirectionMode = true;
    mTargetUpdated = true;
    
    //std::cout << "this " << this << " setGrowthTargetDirection " << mGrowthTargetDirection << "\n";
}


void
TraceGrowthControl::resetGrowthCount()
{
    mGrowthCount = 0;
}

void
TraceGrowthControl::update()
{
//    std::cout << "TraceGrowthControl::update()\n";
//    std::cout << "this " << this << "\n";
//    std::cout << "seg name " << mBodySegmentName.toStdString() << "\n";
//    std::cout << "active " << mActive << " growthCount " << mGrowthCount << " maxGrowthCount " << mGrowthMaxCount << "\n";
    
    if( mActive == false ) return;
    if( mTargetUpdated == false ) return;
    if( mBodySegmentName == "" )
    {
        mActive = false;
        return;
    }
    if( mGrowthMaxCount > 0 && mGrowthCount >= mGrowthMaxCount )
    {
        mActive = false;
        return;
    }
    
    double currentTime = base::Tools::get().milisecs();
    
    //std::cout << "currentTime " << currentTime << " mNextGrowthTime " << mNextGrowthTime << "\n";
    
    if( currentTime < mNextGrowthTime ) return;
        
    BodySimulation& bodySim = BodySimulation::get();
    MathTools& mathTools = MathTools::get();
    BodySegment* segment = bodySim.bodySegment(mBodySegmentName);
    
    if( segment == NULL )
    {
        if( mNewSegmentStarted == false )
        {
            mNewSegmentRootPosition = mGrowthTargetPosition;
            mNewSegmentStarted = true;
            
            return;
        }
        else
        {
            vis2::Vector3f rootDir;
            
            if( mTargetDirectionMode == false ) rootDir = mNewSegmentRootPosition - mGrowthTargetPosition;
            else rootDir = mGrowthTargetDirection;
            
            float rootDirLength = rootDir.length();
            
            if( rootDirLength >= mGrowthMinDistance && rootDirLength <= mGrowthMaxDistance )
            {
                bodySim.event().addEvent( new AddBodySegmentEvent( mBodySegmentName, mNewSegmentRootPosition, rootDir, false, 0.0, mGrowthDuration ) );
                mPrevousGrowthTime = currentTime;
                mNextGrowthTime = mPrevousGrowthTime + mGrowthInterval;
                mNewSegmentStarted = false;
                mTargetUpdated = false;
            }
            
            return;
        }
    }

    int segmentSprintCount = segment->springs().size();
    if( segmentSprintCount == 0 ) return;
    
    vis2::Vector3f segmentTipPos = segment->spring( segmentSprintCount - 1)->massPoint2()->position();
    vis2::Vector3f extensionDirAbs;
    
    if( mTargetDirectionMode ==  false ) extensionDirAbs = mGrowthTargetPosition - segmentTipPos;
    else extensionDirAbs = mGrowthTargetDirection;
    extensionDirAbs.z = 0.0;
    
    float extensionLength = extensionDirAbs.length();
        
    //std::cout << "segmentTipPos " << segmentTipPos << " mGrowthTargetPosition " << mGrowthTargetPosition << " extensionDirAbs " << extensionDirAbs << " extensionLength " << extensionLength << " mGrowthMinDistance " << mGrowthMinDistance << " mGrowthMaxDistance " << mGrowthMaxDistance << "\n";
    
    if( extensionLength >= mGrowthMinDistance && extensionLength <= mGrowthMaxDistance )
    {
        vis2::Vector3f prevSpringDir = segment->spring( segmentSprintCount - 1 )->direction();
        
        //vis2::Vector3f prevSpringDir = segment->spring( segmentSprintCount - 1 )->worldRestDir();
                
        vis2::Vector3f extensionDirRel = mathTools.abs2relDirection(prevSpringDir, extensionDirAbs);
        
        //vis2::Vector3f extensionDirRel = mathTools.rel2absDirection(prevSpringDir, extensionDirAbs);

        
        extensionDirRel.z = 0.0;
        
        //std::cout << "extensionDirAbs " << extensionDirAbs << " prevSpringDir " << prevSpringDir << " extensionDirRel " << extensionDirRel << "\n";
        
        //std::cout << "prevSpringDir " << prevSpringDir << " extensionDirRel " << extensionDirRel << "/n";
        
        /*
         MathTools::get().rel2absDirection(prevSpring->direction(), pDirection);
         */
    
        bodySim.event().addEvent( new ExtendBodySegmentEvent( mBodySegmentName, extensionDirRel, -1.0, mGrowthWidth, mGrowthDuration ) );
        mPrevousGrowthTime = currentTime;
        mNextGrowthTime = mPrevousGrowthTime + mGrowthInterval;
        mGrowthCount++;
        mTargetUpdated = false;
        
        //std::cout << "mNextGrowthTime " << mNextGrowthTime << " mGrowthCount " << mGrowthCount << "\n";
    }
    
}

#pragma mark TraceGrowthControlManager implementation

TraceGrowthControlManager::TraceGrowthControlManager()
{}

TraceGrowthControlManager::~ TraceGrowthControlManager()
{
    QHashIterator<base::String, TraceGrowthControl*> traceIter( mTraceGrowthControls );

    while (traceIter.hasNext())
    {
        traceIter.next();
        delete traceIter.value();
    }
    
    mTraceGrowthControls.clear();
}

TraceGrowthControl*
TraceGrowthControlManager::growthControl( const base::String& pBodySegmentName ) throw (base::Exception)
{
    if( mTraceGrowthControls.contains(pBodySegmentName) == false ) throw(base::Exception( "ERR_OUT_OF_BOUNDS", base::String("No Growth Control found for BodySegment %1").arg(pBodySegmentName), __FILE__, __FUNCTION__, __LINE__ ));
    
    return mTraceGrowthControls[ pBodySegmentName ];
}

void
TraceGrowthControlManager::addTraceControl( TraceGrowthControl* pControl )
{
    if( mTraceGrowthControls.contains( pControl->bodySegmentName() ) == false )
    {
        mTraceGrowthControls.insert( pControl->bodySegmentName(), pControl );
    }
    else
    {
        delete mTraceGrowthControls[ pControl->bodySegmentName() ];
        mTraceGrowthControls[ pControl->bodySegmentName() ] = pControl;
    }
}

void
TraceGrowthControlManager::removeTraceControl( const base::String& pControlName )
{
    if( mTraceGrowthControls.contains( pControlName ) )
    {
        TraceGrowthControl* control = mTraceGrowthControls[ pControlName ];
        
        mTraceGrowthControls.remove( pControlName );
        
        delete control;
    }
}

void
TraceGrowthControlManager::update()
{
    QList<base::String>	bodySegmentNames = mTraceGrowthControls.keys();
    int bodySegmentCount = bodySegmentNames.size();
    
    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
    {
        base::String& bodySegmentName = bodySegmentNames[bsI];
        TraceGrowthControl* control = mTraceGrowthControls[bodySegmentName];
        
        control->update();
        if( control->finished() == true )
        {
            mTraceGrowthControls.remove( bodySegmentName );
            delete control;
        }
    }
}

#pragma mark SkeletonTraceGrowthControl implementation

SkeletonTraceGrowthControl::SkeletonTraceGrowthControl( int pSkeletonId, const base::String& pSkeletonJointName, const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pGrowthMaxCount )
: TraceGrowthControl( pBodySegmentName, pGrowthMinDistance, pGrowthMaxDistance, pGrowthWidth, pGrowthDuration, pGrowthInterval, pGrowthMaxCount )
, mSkeletonId( pSkeletonId )
, mSkeletonJointName( pSkeletonJointName )
{
    Skeleton* skeleton = BodySimulation::get().skeleton( mSkeletonId );
    if( skeleton != NULL ) mJointPos = skeleton->getJointPoint(mSkeletonJointName)->position();
    
    mMinJointVel = 0.0;
    mMaxJointVel = 0.045;
}

SkeletonTraceGrowthControl::SkeletonTraceGrowthControl( const SkeletonTraceGrowthControl& pControl )
: TraceGrowthControl( pControl )
, mSkeletonId( pControl.mSkeletonId )
, mSkeletonJointName( pControl.mSkeletonJointName )
{
    Skeleton* skeleton = BodySimulation::get().skeleton( mSkeletonId );
    if( skeleton != NULL ) mJointPos = skeleton->getJointPoint(mSkeletonJointName)->position();
}

SkeletonTraceGrowthControl::~SkeletonTraceGrowthControl()
{}
    
const SkeletonTraceGrowthControl&
SkeletonTraceGrowthControl::operator=( const SkeletonTraceGrowthControl& pControl )
{
    TraceGrowthControl::operator=(pControl);
    
    mSkeletonId = pControl.mSkeletonId;
    mSkeletonJointName = pControl.mSkeletonJointName;
    
    return *this;
}

void
SkeletonTraceGrowthControl::update()
{
    //std::cout << "SkeletonTraceGrowthControl::update()\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    vis2::Math& math = vis2::Math::get();
    
    Skeleton* skeleton = bodySim.skeleton( mSkeletonId );
    
    if( skeleton == NULL ) return;
    
    MassPoint3D* skeletonJointPoint = skeleton->getJointPoint(mSkeletonJointName);
    
    if( skeletonJointPoint == NULL ) return;
    
    vis2::Vector3f newJointPos = skeletonJointPoint->position();
    
    //std::cout << "mJointPos " << mJointPos << " newJointPos " << newJointPos << "\n";
    
    if( mJointPos == newJointPos ) return;
    if( mJointVel.x == 0.0 && mJointVel.y == 0.0 )
    {
        mJointVel = newJointPos - mJointPos;
        return;
    }
    
    mJointPos = newJointPos;
    
    setGrowthTargetPosition(mJointPos);
    
    float jointVel = mJointVel.length();
   
//    if( jointVel > mMaxJointVel ) mMaxJointVel = jointVel;
//    if( jointVel < mMinJointVel ) mMinJointVel = jointVel;
//    
//    std::cout << "joint vel min " << mMinJointVel << " max  " << mMaxJointVel << "\n";
    
    float maxWidth = 2.0;
    
    setGrowthWidth( maxWidth * ( 1.0 - ( jointVel - mMinJointVel ) / ( mMaxJointVel - mMinJointVel ) )  );
    
    int tmpGrowthCount = mGrowthCount;
    
    TraceGrowthControl::update();
    
    if( mGrowthCount > tmpGrowthCount )
    {
        base::String neuronName = base::String("%1_neuron%2").arg(mBodySegmentName).arg(tmpGrowthCount);
        base::String motorName = base::String("%1_motor%2").arg(mBodySegmentName).arg(tmpGrowthCount);
        
        bodySim.event().addEvent( new CreateNeuronEvent( neuronName, 0.0, 0.0, 1.0, math.random(0.001, 0.1), 0.0, math.random(0.1, 1.0), 1.0, 0) );
        bodySim.event().addEvent( new CreateDirMotorEvent( motorName, neuronName, mBodySegmentName, tmpGrowthCount, vis2::Vector3f( math.random(-1.0, 1.0), math.random(-1.0, 1.0), 0.0 ), vis2::Vector3f( math.random(-1.0, 1.0), math.random(-1.0, 1.0), 0.0 ) ) );
    }
    
    // CreateNeuronEvent( const base::String& pNeuronName, float pActivity, float pMinActivity, float pMaxActivity, float pGain, float pDecay, float pFireThreshold, float pFireDecay, int pRefractoryPeriod );
    // CreateDirMotorEvent( const base::String& pMotorName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex, const vis2::Vector3f& pMinDir, const vis2::Vector3f& pMaxDir );
    
    mJointVel.x = 0.0;
    mJointVel.y = 0.0;
}
