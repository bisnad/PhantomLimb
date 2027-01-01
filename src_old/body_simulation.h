/** \file body_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 5/16/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _body_simulation_h_
#define _body_simulation_h_

#include <iso_base/iso_base_includes.h>
#include <iso_data/iso_data_singleton.h>
#include <iso_event/iso_event_manager.h>
#include "spring_simulation.h"
#include "neural_simulation.h"
#include "body_segment.h"
#include "body_node.h"
#include "boundary.h"
#include "trace_growth.h"

namespace iso
{
    
class Skeleton;
class SkeletonTrackData;
class Hull;
class ContourTrackData;
    
#pragma mark MotorNeuron Defintion

class MotorNeuron
{
public:
    friend class BodySimulation;
    friend class MotorSetting;
    friend class SimulationSettingsManager;
    
    MotorNeuron( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
	virtual ~MotorNeuron();
	
    const base::String& name() const;
    const Neuron* neuron() const;
    const BodySegment* segment() const;
    const DirSpring3D* spring() const;
    
	void setMinNeuralActivity( float pMinNeuralActivity );
	void setMaxNeuralActivity( float pMaxNeuralActivity );
    void setEffectScale( float pEffectScale );
    
    float activity() const;
    float minActivity() const;
    float maxActivity() const;
    float effectScale() const;
	
	virtual void update() = 0;
    
    virtual operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const MotorNeuron& pMotor )
    {
        pOstream << base::String( pMotor ).toStdString();
        return pOstream;
    };
	
protected:
    MotorNeuron( Neuron* pNeuron, DirSpring3D* pSpring );
    MotorNeuron( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    base::String mName;
	Neuron* mNeuron;
    BodySegment* mBodySegment;
	DirSpring3D* mSpring;
    
	float mMinNeuralActivity;
	float mMaxNeuralActivity;
    float mEffectScale;
};
    
#pragma mark DirMotor Defintion

class DirMotor : public MotorNeuron
{
public:
    friend class BodySimulation;
    friend class MotorSetting;
    friend class DirMotorSetting;
    friend class SimulationSettingsManager;
    
    DirMotor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
    ~DirMotor();
    
    const vis2::Vector3f& minDirection() const;
    const vis2::Vector3f& maxDirection() const;
    void setMinDirection( const vis2::Vector3f& pMinDir );
    void setMaxDirection( const vis2::Vector3f& pMaxDir );
    
    void update();
    
    operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const DirMotor& pMotor )
    {
        pOstream << base::String( pMotor ).toStdString();
        return pOstream;
    };
    
protected:
    DirMotor( Neuron* pNeuron, DirSpring3D* pSpring );
    DirMotor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    vis2::Vector3f mMinDir;
    vis2::Vector3f mMaxDir;
};

#pragma mark LengthMotor Defintion

class LengthMotor : public MotorNeuron
{
public:
    friend class BodySimulation;
    friend class MotorSetting;
    friend class LengthMotorSetting;
    friend class SimulationSettingsManager;
    
	LengthMotor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
	~LengthMotor();
    
    float minLength() const;
    float maxLength() const;
    void setMinLength( float pMinLength );
    void setMaxLength( float pMaxLength );
	
	void update();
    
    operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const LengthMotor& pMotor )
    {
        pOstream << base::String( pMotor ).toStdString();
        return pOstream;
    };
	
protected:
    LengthMotor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    float mMinLength;
    float mMaxLength;
};

#pragma mark SensorNeuron Definition

class SensorNeuron
{
public:
    friend class BodySimulation;
    friend class SensorSetting;
    friend class SimulationSettingsManager;
    friend class Skeleton;
    
    SensorNeuron( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
	virtual ~SensorNeuron();
	
    const base::String& name() const;
    const Neuron* neuron() const;
    const BodySegment* segment() const;
    const DirSpring3D* spring() const;
    float activity() const;
    float effectScale() const;
    
    void setEffectScale( float pEffectScale );
    
	virtual void update() = 0;
    
    virtual operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const SensorNeuron& pSensor )
    {
        pOstream << base::String( pSensor ).toStdString();
        return pOstream;
    };
	
protected:
    SensorNeuron( Neuron* pNeuron, DirSpring3D* pSpring );
    SensorNeuron( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    base::String mName;
	Neuron* mNeuron;
    BodySegment* mBodySegment;
	DirSpring3D* mSpring;
    
    float mEffectScale;
};
    
#pragma mark DirSensor Defintion
    
class DirSensor : public SensorNeuron
{
public:
    friend class BodySimulation;
    friend class DirSensorSetting;
    friend class SimulationSettingsManager;
    friend class Skeleton;
    
    DirSensor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
    ~DirSensor();
    
    const vis2::Vector3f& minDirection() const;
    const vis2::Vector3f& maxDirection() const;
    void setMinDirection( const vis2::Vector3f& pMinDir );
    void setMaxDirection( const vis2::Vector3f& pMaxDir );
    
    void update();
    
    operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const DirSensor& pSensor )
    {
        pOstream << base::String( pSensor ).toStdString();
        return pOstream;
    };
    
protected:
    DirSensor( Neuron* pNeuron, DirSpring3D* pSpring );
    DirSensor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    vis2::Vector3f mMinDir;
    vis2::Vector3f mMaxDir;
};

#pragma mark LengthSensor Defintion

class LengthSensor : public SensorNeuron
{
public:
    friend class BodySimulation;
    friend class LengthSensorSetting;
    friend class SimulationSettingsManager;
    friend class Skeleton;
    
    LengthSensor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex );
	~LengthSensor();
    
    float minLength() const;
    float maxLength() const;
    void setMinLength( float pMinLength );
    void setMaxLength( float pMaxLength );
	
	void update();
    
    operator base::String() const;
    
    friend std::ostream& operator << ( std::ostream& pOstream, const LengthSensor& pSensor )
    {
        pOstream << base::String( pSensor ).toStdString();
        return pOstream;
    };
	
protected:
    LengthSensor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring );
    
    float mMinLength;
    float mMaxLength;
};
    
#pragma mark PointAttraction Definition
    
class PointAttraction
{
public:
    PointAttraction( const base::String& pName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce );
    ~PointAttraction();
    
    const base::String& name() const;
    const base::String& segmentName() const;
    int massPointIndex() const;
    const vis2::Vector3f& attractionPosition() const;
    float attractionForce() const;
    
    void setMassPointIndex( int pMassPointIndex );
    void setAttractionPosition( const vis2::Vector3f& pAttractionPosition );
    void setAttractionForce( float pAttractionForce );
    
    void update();
    
protected:
    base::String mName;
    base::String mSegmentName;
    int mMassPointIndex;
    
    vis2::Vector3f mAttractionPosition;
    float mAttractionForce;

    BodySegment* mBodySegment;

    vis2::Vector3f mForceVector;
};
    
#pragma mark SkeletonAttachent Definition
    
class SkeletonAttachment
{
public:
    SkeletonAttachment( const base::String& pName, const base::String& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const base::String& pSkelJointName ); // skeleton attachment via mass point attachment
    SkeletonAttachment( const base::String& pName, const base::String& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const base::String& pSkelJoint1Name, const base::String& pSkelJoint2Name, float pAttachOffset, bool pMirrored = false ); // skeleton extension via spring attachment
    ~SkeletonAttachment();
    
    const base::String& name() const;
    const base::String& segmentName() const;
    int massPointIndex() const;
    int springIndex() const;
    int skeletonIndex() const;
    const base::String& skelJoint1Name() const;
    const base::String& skelJoint2Name() const;
    bool valid() const;
    float attachmentOffset() const;
    float attachmentStiffness() const;
    float attachmentMaxStiffness() const;
    bool mirrored() const;
    bool fullyAttached() const;
    
    void setAttachmentOffset(float pAttachmentOffset);
    void setAttachmentStiffness(float pAttachmentStiffness);

    void update();
    
protected:
    base::String mName;
    base::String mSegmentName;
    int mMassPointIndex;
    int mSpringIndex;
    int mSkeletonIndex;
    base::String mSkelJoint1Name;
    base::String mSkelJoint2Name;
    bool mMirrored;
    
    BodySegment* mBodySegment;
    MassPoint3D* mSegmentMassPoint;
    DirSpring3D* mSegmentSpring;
    Skeleton* mSkeleton;
    MassPoint3D* mSkelPoint1;
    MassPoint3D* mSkelPoint2;
    float mAttachOffset;
    
    bool mAttachmentValid;
    bool mFullyAttached;
    vis2::Vector3f mAttachStartPos;
    vis2::Vector3f mAttachEndPos;
    float mAttachmentStiffness;
    float mAttachmentStiffnessIncr;
    float mAttachmentMaxStiffness;
    float mAttachmentMinDist;
    float mOrigMass1;
    float mOrigMass2;
};

    
    
//#pragma mark HullAttachent Definition
//    
//class HullAttachment
//{
//public:
//    HullAttachment( const base::String& pName, const base::String& pSegmentName, unsigned int pSpringIndex, unsigned int pHullIndex, unsigned int pHullPointIndex );
//    ~HullAttachment();
//    
//    const base::String& name() const;
//    const base::String& segmentName() const;
//    int springIndex() const;
//    int hullIndex() const;
//    int hullPointIndex() const;
//    bool valid() const;
//    float attachmentStiffness() const;
//    float attachmentMaxStiffness() const;
//    bool mirrored() const;
//    bool fullyAttached() const;
//    
//    void setAttachmentStiffness(float pAttachmentStiffness);
//    
//    void update();
//    
//protected:
//    base::String mName;
//    base::String mSegmentName;
//    int mSpringIndex;
//    int mHullIndex;
//    int mHullPointIndex;
//    bool mMirrored;
//    
//    BodySegment* mBodySegment;
//    DirSpring3D* mSegmentSpring;
//    Skeleton* mSkeleton;
//    MassPoint3D* mSkelPoint1;
//    MassPoint3D* mSkelPoint2;
//    float mAttachOffset;
//    
//    bool mAttachmentValid;
//    bool mFullyAttached;
//    vis2::Vector3f mAttachStartPos;
//    vis2::Vector3f mAttachEndPos;
//    float mAttachmentStiffness;
//    float mAttachmentStiffnessIncr;
//    float mAttachmentMaxStiffness;
//    float mAttachmentMinDist;
//    float mOrigMass1;
//    float mOrigMass2;
//};

    
#pragma mark BodySimulation Definition

class BodySimulation : public data::Singleton< BodySimulation >
{
public:
    friend class SerializeTools;
    
    friend class BodySegment;
    friend class BodyNode;
    friend class MotorNeuron;
    friend class SensorNeuron;
    friend class DirMotor;
    friend class DirSensor;
    friend class NeuralSimulation;
    
	BodySimulation();
	~BodySimulation();
    
    event::EventManager& event();
    
    float springStepSize() const;
    int springStepCount() const;
    void setSpringSimStepSize( float pSpringSimStepSize );
    void setSpringSimStepCount( unsigned int pSpringSimStepCount );
    
    BodySegment* bodySegment( unsigned int pSegmentIndex );
    BodySegment* bodySegment( const base::String& pName );
    QVector< BodySegment* > bodySegments( const base::String& pNamePattern );
    int bodySegmentIndex( const base::String& pName ) const;
    QVector< BodySegment* >& bodySegments();
    const QVector< BodySegment* >& bodySegments() const;
    BodyNode* bodyNode( unsigned int pBodyIndex );
    QVector< BodyNode* >& bodyNodes();
    const QVector< BodyNode* >& bodyNodes() const;
    
    Boundary* boundary( const base::String& pBoundaryName );
    const Boundary* boundary( const base::String& pBoundaryName ) const;
    QVector< Boundary* > boundaries( const base::String& pNamePattern );
    QVector< Boundary* > segmentBoundaries( const base::String& pBodySegmentName );
    const QVector< Boundary* >& boundaries() const;
	void addBoundary( const Boundary& pBoundary );
    void changeBoundary( const Boundary& pBoundary, const base::String& pBoundaryName );
    void removeBoundary( const base::String& pBoundaryName );
    void addBoundaryAssignment( const base::String& pBoundaryName );
    void addBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName );
    void removeBoundaryAssignment( const base::String& pBoundaryName );
    void removeBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName );
    void removeBoundaryAssignments();
    void removeBoundaryAssignments( const base::String& pSegName );
    
    MotorNeuron* motorNeuron( const base::String& pNeuronName );
    QVector<MotorNeuron*> motorNeurons( const base::String& pNamePattern );
    const QVector< MotorNeuron* >& motorNeurons() const;
    SensorNeuron* sensorNeuron( const base::String& pNeuronName );
    QVector<SensorNeuron*> sensorNeurons( const base::String& pNamePattern );
    const QVector< SensorNeuron* >& sensorNeurons() const;
    
    // point attraction functions
    PointAttraction* pointAttraction( const base::String& pName );
    QVector< PointAttraction* > pointAttractions( const base::String& pNamePattern );
    void addPointAttraction( PointAttraction* pAttraction );
    void removePointAttraction( PointAttraction* pPointAttraction );

    // skeleton functions
    Skeleton* skeleton(unsigned int pSkeletonIndex);
    QVector< Skeleton* >& skeletons();
    void addSkeletons( int pSkeletonCount );
    void updateSkeleton( const SkeletonTrackData& pSkeletonTrackData );
    
    SkeletonAttachment* skeletonAttachment( const base::String& pName );
    QVector< SkeletonAttachment* > skeletonAttachments( const base::String& pNamePattern );
    void addSkeletonAttachment( SkeletonAttachment* pAttachment );
    void removeSkeletonAttachment( SkeletonAttachment* pAttachment );
    void setSkeletonAttachmentOffset( const base::String& pName, float pAttachOffset );
    
//    // hull functions
//    Hull* hull(unsigned int pHullIndex);
//    QVector< Hull* >& hulls();
//    void addHulls( int pHullCount );
//    void updateHull( const ContourTrackData& pContourTrackData );
    
    
	void update();
    
    void removeMotorNeurons();
    void removeSensorNeurons();
    void removeBoundaries();
    void removeBodySegments();
    
    void save( const base::String& pFilename = base::String("") );
    void restore( const base::String& pFilename = base::String("") );
    
protected:    
    void addBodySegment( BodySegment* pSegment );
    void removeBodySegment( BodySegment* pSegment );
    void addBodyNode( BodyNode* pNode );
    void removeBodyNode( BodyNode* pNode );
    void addMotorNeuron( MotorNeuron* pNeuron );
    void removeMotorNeuron( MotorNeuron* pNeuron );
    void removeMotorNeuron( const base::String& pMotorNeuronName );
	void addSensorNeuron( SensorNeuron* pNeuron );
    void removeSensorNeuron( SensorNeuron* pNeuron );
    void removeSensorNeuron( const base::String& pSensorNeuronName );
    void removeNeuron( Neuron* pNeuron );
    
    static base::String sFilename;
    
    float mSpringSimStepSize;
    unsigned int mSpringSimStepCount;
    
    QVector< BodySegment* > mBodySegments;
    QHash< base::String, BodySegment* > mNameBodySegmentMap;
    QVector< BodyNode* > mBodyNodes;
    QHash< base::String, QVector<BodySegment*> > mCreatureSegmentMap;
    
    QVector< Boundary* > mBoundaries;
    QHash< base::String, Boundary* > mNameBoundaryMap;
    QMultiHash< BodySegment*, Boundary* > mSegmentBoundaryMap;
    QMultiHash< Boundary*, BodySegment* > mBoundarySegmentMap;
    QVector< MassPoint3D* > mMasspointRepulsionLog;
    
    void updateBoundaries();
    void updateBoundaryCollision( BodySegment* pSegment, Boundary* pBoundary );
    void updateBoundaryRepulsion( BodySegment* pSegment, Boundary* pBoundary );
    void updateBoundaryWrap( const QVector< BodySegment*>& pSegments, Boundary* pBoundary );
    
    // neuron stuff
	QVector< MotorNeuron* > mMotorNeurons;
    QHash< base::String, MotorNeuron* > mNameMotorNeuronMap;
	QVector< SensorNeuron* > mSensorNeurons;
    QHash< base::String, SensorNeuron* > mNameSensorNeuronMap;
    
    // point attraction stuff
    QVector< PointAttraction* > mPointAttractions;
    QHash< base::String, PointAttraction* > mNamePointAttractionMap;
    
    // skeleton stuff
    QVector< Skeleton* > mSkeletons;
    QVector< SkeletonAttachment* > mSkeletonAttachments;
    QHash< base::String, SkeletonAttachment* > mNameSkeletonAttachmentMap;
    
    // hull stuff
    QVector< Hull* > mHulls;
    //QVector< HullAttachment* > mHUllAttachments;
    //QHash< base::String, HullAttachment* > mNameHullAttachmentMap;
    
    event::EventManager mEventManager;
    
    // debug growth control
    vis2::Vector3f mGrowthTargetPos;
};
    
};


#endif