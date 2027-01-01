/** \file dab_pl_sim_body_segment.h
* manages the mechanical properties of a single body segment
*/


#ifndef _dab_pl_sim_body_segment_h_
#define _dab_pl_sim_body_segment_h_

#include "dab_pl_sim_spring_simulation.h"

#include <string>
#include <vector>
#include <iostream>

namespace dab
{

namespace pl
{

class BodyNode;
class MotorNeuron;
class SensorNeuron;

class BodySegment
{
public:
    friend class BodyNode;
    friend class SerializeTools;

    BodySegment(const Vectorf<3>& pRootPosition);
    BodySegment(std::vector< DirSpring3D* > pSprings);
    BodySegment(std::vector< DirSpring3D* > pSprings, std::vector<float> pWidthProfile);
    BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition);
    BodySegment(const std::string& pName, std::vector< DirSpring3D* > pSprings);
    BodySegment(const std::string& pName, std::vector< DirSpring3D* > pSprings, std::vector<float> pWidthProfile);
    BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth);
    BodySegment(const std::string& pName, BodySegment* pPreviousSegment, unsigned int pPointIndex, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth);

    ~BodySegment();

    const std::string& name() const;
    int id() const;

    BodyNode* node();
    const BodyNode* node() const;

    int springIndex(const DirSpring3D* pSpring) const;
    const DirSpring3D* spring(unsigned int pSpringIndex) const;
    DirSpring3D* spring(unsigned int pSpringIndex);
    const std::vector< DirSpring3D* >& springs() const;

    const MassPoint3D* massPoint(unsigned int pMassPointIndex) const;
    MassPoint3D* massPoint(unsigned int pMassPointIndex);

    const std::vector< float >& widthProfile() const;

    static void configureSpringLength(float pSpringLength);
    static void configureSpringLengthStiffness(float pSpringLengthStiffness);
    static void configureSpringDirStiffness(float pSpringDirStiffness);
    static void configureSpringDamping(float pSpringDamping);
    static void configurePointMass(float pPointMass);
    static void configureWidth(float pWidth);

    void setSpringLength(float pSpringLength);
    void setSpringLengthStiffness(float pSpringLengthStiffness);
    void setSpringDirStiffness(float pSpringDirStiffness);
    void setSpringDamping(float pSpringDamping);
    void setPointMass(float pPointMass);
    void fixRoot(bool pFixed);
    void fixTip(bool pFixed);
    void setWidth(float pWidth);

    void setSpringLength(int pSpringIndex, float pSpringLength);
    void setSpringLengthStiffness(int pSpringIndex, float pSpringLengthStiffness);
    void setSpringDirStiffness(int pSpringIndex, float pSpringDirStiffness);
    void setSpringDamping(int pSpringIndex, float pSpringDamping);
    void setPointMass(int pPointIndex, float pPointMass);
    void setWidth(int pWidthIndex, float pWidth);
    void setWidthProfile(const std::vector<float>& pWidthProfile);

    void setDir(int pSpringIndex, const Vectorf<3>& pDir);
    void addDir(int pSpringIndex, const Vectorf<3>& pDir);

    void extend(const Vectorf<3>& pDirection, float pWidth = -1.0);
    void extend(const Vectorf<3>& pDirection, float pMassPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pWidth = -1.0);
    void shorten();

    BodySegment* fracture(int pIndex);
    BodySegment* fracture(const Vectorf<3>& pPosition);
    BodySegment* fracture(int pIndex, const std::string& pName);
    BodySegment* fracture(const Vectorf<3>& pPosition, const std::string& pName);
    void append(BodySegment* pSegment); // appends the segment
    void attach(BodySegment* pSegment); // attaches the segment at closest point
    void attach(BodySegment* pSegment, unsigned int pPointIndex); // attaches the segment at specified point
    void detach(BodySegment* pSegment);
    void detach(); // detach this body segments from all body segments it is connected to
    void join(BodySegment* pSegment); // fuses the two segments into a single one

    const std::vector< MotorNeuron* >& motorNeurons() const;
    const std::vector< SensorNeuron* >& sensorNeurons() const;

    void addMotorNeuron(MotorNeuron* pMotorNeuron);
    void addSensorNeuron(SensorNeuron* pSensorNeuron);
    void removeMotorNeuron(MotorNeuron* pMotorNeuron);
    void removeSensorNeuron(SensorNeuron* pSensorNeuron);

    void update();

protected:
    static int sId;
    static float sSpringLength;
    static float sSpringLengthStiffness;
    static float sSpringDirStiffness;
    static float sSpringDamping;
    static float sPointMass;
    static float sWidth;

    int mId;
    std::string mName;

    float mSpringLength;
    float mPointMass;
    float mSpringLengthStiffness;
    float mSpringDirStiffness;
    float mSpringDamping;
    bool mRootFixed;
    bool mTipFixed;
    float mWidth;

    Vectorf<3> mRootPosition;
    std::vector< DirSpring3D* > mSprings;
    std::vector<float> mWidthProfile;
    BodyNode* mBodyNode;

    std::vector< MotorNeuron* > mMotorNeurons;
    std::vector< SensorNeuron* > mSensorNeurons;
};

};
    
};

#endif
