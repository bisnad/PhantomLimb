/** \file dab_pl_sim_body_simulation.h
*  Plant
*
*  Created by Daniel Bisig on 5/16/12.
*  Copyright 2012 __MyCompanyName__. All rights reserved.
*
*/

#ifndef _dab_pl_sim_body_simulation_h_
#define _dab_pl_sim_body_simulation_h_

# include "dab_pl_math_tools.h"

#include "dab_singleton.h"
//#include <iso_event/iso_event_manager.h>
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_node.h"
//#include "boundary.h"
//#include "trace_growth.h"

#include <string>
#include <vector>
#include <map>

namespace dab
{

namespace pl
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

    MotorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    virtual ~MotorNeuron();

    const std::string& name() const;
    const Neuron* neuron() const;
    const BodySegment* segment() const;
    const DirSpring3D* spring() const;

    void setMinNeuralActivity(float pMinNeuralActivity);
    void setMaxNeuralActivity(float pMaxNeuralActivity);
    void setEffectScale(float pEffectScale);

    float activity() const;
    float minActivity() const;
    float maxActivity() const;
    float effectScale() const;

    virtual void update() = 0;

    virtual operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const MotorNeuron& pMotor)
    {
        pOstream << std::string(pMotor);
        return pOstream;
    };

protected:
    MotorNeuron(Neuron* pNeuron, DirSpring3D* pSpring);
    MotorNeuron(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

    std::string mName;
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

    DirMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    ~DirMotor();

    const Vectorf<3>& minDirection() const;
    const Vectorf<3>& maxDirection() const;
    void setMinDirection(const Vectorf<3>& pMinDir);
    void setMaxDirection(const Vectorf<3>& pMaxDir);

    void update();

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const DirMotor& pMotor)
    {
        pOstream << std::string(pMotor);
        return pOstream;
    };

protected:
    DirMotor(Neuron* pNeuron, DirSpring3D* pSpring);
    DirMotor(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

    Vectorf<3> mMinDir;
    Vectorf<3> mMaxDir;
};

#pragma mark LengthMotor Defintion

class LengthMotor : public MotorNeuron
{
public:
    friend class BodySimulation;
    friend class MotorSetting;
    friend class LengthMotorSetting;
    friend class SimulationSettingsManager;

    LengthMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    ~LengthMotor();

    float minLength() const;
    float maxLength() const;
    void setMinLength(float pMinLength);
    void setMaxLength(float pMaxLength);

    void update();

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const LengthMotor& pMotor)
    {
        pOstream << std::string(pMotor);
        return pOstream;
    };

protected:
    LengthMotor(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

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

    SensorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    virtual ~SensorNeuron();

    const std::string& name() const;
    const Neuron* neuron() const;
    const BodySegment* segment() const;
    const DirSpring3D* spring() const;
    float activity() const;
    float effectScale() const;

    void setEffectScale(float pEffectScale);

    virtual void update() = 0;

    virtual operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const SensorNeuron& pSensor)
    {
        pOstream << std::string(pSensor);
        return pOstream;
    };

protected:
    SensorNeuron(Neuron* pNeuron, DirSpring3D* pSpring);
    SensorNeuron(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

    std::string mName;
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

    DirSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    ~DirSensor();

    const Vectorf<3>& minDirection() const;
    const Vectorf<3>& maxDirection() const;
    void setMinDirection(const Vectorf<3>& pMinDir);
    void setMaxDirection(const Vectorf<3>& pMaxDir);

    void update();

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const DirSensor& pSensor)
    {
        pOstream << std::string(pSensor);
        return pOstream;
    };

protected:
    DirSensor(Neuron* pNeuron, DirSpring3D* pSpring);
    DirSensor(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

    Vectorf<3> mMinDir;
    Vectorf<3> mMaxDir;
};

#pragma mark LengthSensor Defintion

class LengthSensor : public SensorNeuron
{
public:
    friend class BodySimulation;
    friend class LengthSensorSetting;
    friend class SimulationSettingsManager;
    friend class Skeleton;

    LengthSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    ~LengthSensor();

    float minLength() const;
    float maxLength() const;
    void setMinLength(float pMinLength);
    void setMaxLength(float pMaxLength);

    void update();

    operator std::string() const;

    friend std::ostream& operator << (std::ostream& pOstream, const LengthSensor& pSensor)
    {
        pOstream << std::string(pSensor);
        return pOstream;
    };

protected:
    LengthSensor(const std::string& pName, Neuron* pNeuron, DirSpring3D* pSpring);

    float mMinLength;
    float mMaxLength;
};

#pragma mark PointAttraction Definition

class PointAttraction
{
public:
    PointAttraction(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, const Vectorf<3>& pAttractionPosition, float pAttractionForce);
    ~PointAttraction();

    const std::string& name() const;
    const std::string& segmentName() const;
    int massPointIndex() const;
    const Vectorf<3>& attractionPosition() const;
    float attractionForce() const;

    void setMassPointIndex(int pMassPointIndex);
    void setAttractionPosition(const Vectorf<3>& pAttractionPosition);
    void setAttractionForce(float pAttractionForce);

    void update();

protected:
    std::string mName;
    std::string mSegmentName;
    int mMassPointIndex;

    Vectorf<3> mAttractionPosition;
    float mAttractionForce;

    BodySegment* mBodySegment;

    Vectorf<3> mForceVector;
};

#pragma mark SkeletonAttachent Definition

class SkeletonAttachment
{
public:
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const std::string& pSkelJointName); // skeleton attachment via mass point attachment
    SkeletonAttachment(const std::string& pName, const std::string& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const std::string& pSkelJoint1Name, const std::string& pSkelJoint2Name, float pAttachOffset, bool pMirrored = false); // skeleton extension via spring attachment
    ~SkeletonAttachment();

    const std::string& name() const;
    const std::string& segmentName() const;
    int massPointIndex() const;
    int springIndex() const;
    int skeletonIndex() const;
    const std::string& skelJoint1Name() const;
    const std::string& skelJoint2Name() const;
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
    std::string mName;
    std::string mSegmentName;
    int mMassPointIndex;
    int mSpringIndex;
    int mSkeletonIndex;
    std::string mSkelJoint1Name;
    std::string mSkelJoint2Name;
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
    Vectorf<3> mAttachStartPos;
    Vectorf<3> mAttachEndPos;
    float mAttachmentStiffness;
    float mAttachmentStiffnessIncr;
    float mAttachmentMaxStiffness;
    float mAttachmentMinDist;
    float mOrigMass1;
    float mOrigMass2;
};

#pragma mark BodySimulation Definition

class BodySimulation : public Singleton< BodySimulation >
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

    //!!event::EventManager& event();

    float springStepSize() const;
    int springStepCount() const;
    void setSpringSimStepSize(float pSpringSimStepSize);
    void setSpringSimStepCount(unsigned int pSpringSimStepCount);

    BodySegment* bodySegment(unsigned int pSegmentIndex);
    BodySegment* bodySegment(const std::string& pName);
    std::vector< BodySegment* > bodySegments(const std::string& pNamePattern);
    int bodySegmentIndex(const std::string& pName) const;
    std::vector< BodySegment* >& bodySegments();
    const std::vector< BodySegment* >& bodySegments() const;
    BodyNode* bodyNode(unsigned int pBodyIndex);
    std::vector< BodyNode* >& bodyNodes();
    const std::vector< BodyNode* >& bodyNodes() const;

    //!!Boundary* boundary( const base::String& pBoundaryName );
    //!!const Boundary* boundary( const base::String& pBoundaryName ) const;
    //!!QVector< Boundary* > boundaries( const base::String& pNamePattern );
    //!!QVector< Boundary* > segmentBoundaries( const base::String& pBodySegmentName );
    //!!const QVector< Boundary* >& boundaries() const;
    //!!void addBoundary( const Boundary& pBoundary );
    //!!void changeBoundary( const Boundary& pBoundary, const base::String& pBoundaryName );
    //!!void removeBoundary( const base::String& pBoundaryName );
    //!!void addBoundaryAssignment( const base::String& pBoundaryName );
    //!!void addBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName );
    //!!void removeBoundaryAssignment( const base::String& pBoundaryName );
    //!!void removeBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName );
    //!!void removeBoundaryAssignments();
    //!!void removeBoundaryAssignments( const base::String& pSegName );

    MotorNeuron* motorNeuron(const std::string& pNeuronName);
    std::vector<MotorNeuron*> motorNeurons(const std::string& pNamePattern);
    const std::vector< MotorNeuron* >& motorNeurons() const;
    SensorNeuron* sensorNeuron(const std::string& pNeuronName);
    std::vector<SensorNeuron*> sensorNeurons(const std::string& pNamePattern);
    const std::vector< SensorNeuron* >& sensorNeurons() const;

    // point attraction functions
    PointAttraction* pointAttraction(const std::string& pName);
    std::vector< PointAttraction* > pointAttractions(const std::string& pNamePattern);
    void addPointAttraction(PointAttraction* pAttraction);
    void removePointAttraction(PointAttraction* pPointAttraction);

    // skeleton functions
    Skeleton* skeleton(unsigned int pSkeletonIndex);
    std::vector< Skeleton* >& skeletons();
    void addSkeletons(int pSkeletonCount);
    void updateSkeleton(const SkeletonTrackData& pSkeletonTrackData);

    SkeletonAttachment* skeletonAttachment(const std::string& pName);
    std::vector< SkeletonAttachment* > skeletonAttachments(const std::string& pNamePattern);
    void addSkeletonAttachment(SkeletonAttachment* pAttachment);
    void removeSkeletonAttachment(SkeletonAttachment* pAttachment);
    void setSkeletonAttachmentOffset(const std::string& pName, float pAttachOffset);

    void update();

    void removeMotorNeurons();
    void removeSensorNeurons();
    void removeBoundaries();
    void removeBodySegments();

    void save(const std::string& pFilename = std::string(""));
    void restore(const std::string& pFilename = std::string(""));

protected:
    void addBodySegment(BodySegment* pSegment);
    void removeBodySegment(BodySegment* pSegment);
    void addBodyNode(BodyNode* pNode);
    void removeBodyNode(BodyNode* pNode);
    void addMotorNeuron(MotorNeuron* pNeuron);
    void removeMotorNeuron(MotorNeuron* pNeuron);
    void removeMotorNeuron(const std::string& pMotorNeuronName);
    void addSensorNeuron(SensorNeuron* pNeuron);
    void removeSensorNeuron(SensorNeuron* pNeuron);
    void removeSensorNeuron(const std::string& pSensorNeuronName);
    void removeNeuron(Neuron* pNeuron);

    static std::string sFilename;

    float mSpringSimStepSize;
    unsigned int mSpringSimStepCount;

    std::vector< BodySegment* > mBodySegments;
    std::map< std::string, BodySegment* > mNameBodySegmentMap;
    std::vector< BodyNode* > mBodyNodes;
    std::map< std::string, std::vector<BodySegment*> > mCreatureSegmentMap;

    //!!std::vector< Boundary* > mBoundaries;
    //!!std::map< std::string, Boundary* > mNameBoundaryMap;
    //!!std::multimap< BodySegment*, Boundary* > mSegmentBoundaryMap;
    //!!std::multimap< Boundary*, BodySegment* > mBoundarySegmentMap;
    //!!std::vector< MassPoint3D* > mMasspointRepulsionLog;

    //!!void updateBoundaries();
    //!!void updateBoundaryCollision( BodySegment* pSegment, Boundary* pBoundary );
    //!!void updateBoundaryRepulsion( BodySegment* pSegment, Boundary* pBoundary );
    //!!void updateBoundaryWrap( const std::vector< BodySegment*>& pSegments, Boundary* pBoundary );

    // neuron stuff
    std::vector< MotorNeuron* > mMotorNeurons;
    std::map< std::string, MotorNeuron* > mNameMotorNeuronMap;
    std::vector< SensorNeuron* > mSensorNeurons;
    std::map< std::string, SensorNeuron* > mNameSensorNeuronMap;

    // point attraction stuff
    std::vector< PointAttraction* > mPointAttractions;
    std::map< std::string, PointAttraction* > mNamePointAttractionMap;

    // skeleton stuff
    std::vector< Skeleton* > mSkeletons;
    std::vector< SkeletonAttachment* > mSkeletonAttachments;
    std::map< std::string, SkeletonAttachment* > mNameSkeletonAttachmentMap;

    // hull stuff
    std::vector< Hull* > mHulls;

    //!!event::EventManager mEventManager;

    // debug growth control
    Vectorf<3> mGrowthTargetPos;
};

};

};

#endif