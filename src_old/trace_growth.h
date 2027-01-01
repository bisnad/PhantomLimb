/** \file trace_growth.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/27/14.
//
*/

#ifndef _trace_growth_h_
#define _trace_growth_h_

#include <iostream>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_data/iso_data_singleton.h>

namespace iso
{

#pragma mark TraceGrowthControl definition
    
class TraceGrowthControl
{
public:
    TraceGrowthControl();
    TraceGrowthControl( const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pGrowthMaxCount );
    TraceGrowthControl( const TraceGrowthControl& pTraceGrowthControl );
    virtual ~TraceGrowthControl();
    
    const TraceGrowthControl& operator=( const TraceGrowthControl& pTraceGrowthControl );
    
    const base::String& bodySegmentName() const;
    bool active() const;
    bool growing() const;
    bool finished() const;
    
    void setActive( bool pActive );
    void setGrowthTargetPosition( const vis2::Vector3f& pGrowthTargetPosition );
    void setGrowthTargetDirection( const vis2::Vector3f& pGrowthTargetDirection );
    void setGrowthWidth( float pGrowthWidth );
    void setGrowthMinDistance( float pGrowthMinDistance );
    void setGrowthMaxDistance( float pGrowthMaxDistance );
    void setGrowthDuration( double pGrowthDuration );
    void setGrowthInterval( double pGrowthInterval );
    void setGrowthMaxCount( int pGrowthMaxCount );
    
    void resetGrowthCount();
    virtual void update();
    
protected:
    base::String mBodySegmentName;
    vis2::Vector3f mGrowthTargetPosition;
    vis2::Vector3f mGrowthTargetDirection;
    float mGrowthWidth;
    float mGrowthMinDistance;
    float mGrowthMaxDistance;
    double mGrowthDuration;
    double mGrowthInterval;
    int mGrowthMaxCount;
    int mGrowthCount;
    
    double mPrevousGrowthTime;
    double mNextGrowthTime;
    
    bool mActive;
    bool mTargetUpdated;
    bool mTargetDirectionMode;
    bool mNewSegmentStarted;
    vis2::Vector3f mNewSegmentRootPosition;
};
    
#pragma mark TraceGrowthControlManager definition
    
class TraceGrowthControlManager : public data::Singleton< TraceGrowthControlManager >
{
public:
    TraceGrowthControlManager();
    ~TraceGrowthControlManager();
    
    TraceGrowthControl* growthControl( const base::String& pBodySegmentName ) throw (base::Exception);
    void addTraceControl( TraceGrowthControl* pControl );
    void removeTraceControl( const base::String& pControlName );
    void update();
    
protected:
    QHash< base::String, TraceGrowthControl* > mTraceGrowthControls;
};
    
#pragma mark SkeletonTraceGrowthControl definition
    
class SkeletonTraceGrowthControl : public TraceGrowthControl
{
public:
    SkeletonTraceGrowthControl( int pSkeletonId, const base::String& pSkeletonJointName, const base::String& pBodySegmentName, float pGrowthMinDistance, float pGrowthMaxDistance, float pGrowthWidth, double pGrowthDuration, double pGrowthInterval, int pGrowthMaxCount );
    SkeletonTraceGrowthControl( const SkeletonTraceGrowthControl& pControl );
    ~SkeletonTraceGrowthControl();
    
    const SkeletonTraceGrowthControl& operator=( const SkeletonTraceGrowthControl& pControl );
    
    void update();
    
protected:
    int mSkeletonId;
    base::String mSkeletonJointName;
    vis2::Vector3f mJointPos;
    vis2::Vector3f mJointVel;
    
    // debug
    float mMinJointVel;
    float mMaxJointVel;
};
    
};

#endif