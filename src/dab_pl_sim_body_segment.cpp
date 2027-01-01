/** \file dab_pl_sim_body_segment.cpp
*/

#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

int BodySegment::sId = 0;
SpringType BodySegment::sSpringType = SpringType::Directed;
float BodySegment::sSpringLength = 0.05f;
float BodySegment::sSpringLengthStiffness = 0.9f;
float BodySegment::sSpringDirStiffness = 0.1f;
float BodySegment::sSpringTwistStiffness = 0.1f;
float BodySegment::sSpringDamping = 0.3f;
float BodySegment::sPointMass = 0.1f;
float BodySegment::sWidth = 0.0f;

BodySegment::BodySegment(const Vectorf<3>& pRootPosition)
: BodySegment(nextName(), pRootPosition)
{}

BodySegment::BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition)
: mId(sId++)
, mName(pName)
, mSpringType(sSpringType)
, mSpringLength(sSpringLength)
, mPointMass(sPointMass)
, mSpringLengthStiffness(sSpringLengthStiffness)
, mSpringDirStiffness(sSpringDirStiffness)
, mSpringTwistStiffness(sSpringTwistStiffness)
, mSpringDamping(sSpringDamping)
, mRootFixed(false)
, mTipFixed(false)
, mWidth(sWidth)
, mRootPosition(pRootPosition)
, mWidthProfile(1, sWidth)
, mBodyNode(new BodyNode(this))
{
    BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment(const std::vector<DirSpring*>& pSprings)
: BodySegment(nextName(), pSprings)
{}

BodySegment::BodySegment(const std::vector<DirSpring*>& pSprings, const std::vector<float>& pWidthProfile)
: BodySegment(nextName(), pSprings, pWidthProfile)
{}

BodySegment::BodySegment(const std::string& pName, const std::vector<DirSpring*>& pSprings)
: BodySegment(pName, pSprings, { sWidth })
{}

BodySegment::BodySegment(const std::string& pName, const std::vector<DirSpring*>& pSprings, const std::vector<float>& pWidthProfile)
: BodySegment(pName, Vectorf<3>::Zero())
{
    mSprings = pSprings;
    if (!mSprings.empty()) mRootPosition = mSprings[0]->massPoint1()->position();

    if (!pWidthProfile.empty()) mWidth = pWidthProfile.back();
    mWidthProfile.assign(mSprings.size() + 1, mWidth);
    setWidthProfile(pWidthProfile);
}

BodySegment::BodySegment(const std::string& pName, const Vectorf<3>& pRootPosition, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth)
: BodySegment(pName, pRootPosition)
{
    setWidth(-1, pStartWidth);
    extend(pDirection, pEndWidth);
}

BodySegment::BodySegment(const std::string& pName, BodySegment* pPreviousSegment, int pPointIndex, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth)
: BodySegment(pName, Vectorf<3>::Zero())
{
    setWidth(-1, pStartWidth);

    Vectorf<3> direction = pDirection;
    const int pointIndex = std::max(0, std::min(pPointIndex, static_cast<int>(pPreviousSegment->mSprings.size())));
    const MassPoint* attachmentPoint = pPreviousSegment->massPoint(pointIndex);

    if (attachmentPoint != nullptr)
    {
        const Spring* prevSpring = pointIndex > 0 ? pPreviousSegment->mSprings[pointIndex - 1] : pPreviousSegment->mSprings[0]->firstPrevSpring();

        mRootPosition = attachmentPoint->position();
        if (prevSpring != nullptr) direction = frameForNewSpring(*prevSpring) * pDirection;
    }

    extend(direction, pEndWidth);
    pPreviousSegment->attach(this, pointIndex);
    mSprings[0]->setRestDir(pDirection);
    if (AngleSpring* spring = dynamic_cast<AngleSpring*>(mSprings[0]))
    {
        spring->setRestTwist(0.0f);
        spring->resetTwist();
    }
}

BodySegment::~BodySegment()
{
    BodySimulation::get().removeBodySegment(this);
    delete mBodyNode; // detaches this segment

    // motors and sensors remove themselves from these lists
    while (!mMotorNeurons.empty()) delete mMotorNeurons.back();
    while (!mSensorNeurons.empty()) delete mSensorNeurons.back();

    for (DirSpring* spring : mSprings)
    {
        SpringSimulation::get().removeSpring(spring);
        delete spring;
    }
}

Eigen::Matrix3f
BodySegment::frameForNewSpring(const Spring& pPrevSpring) const
{
    return mSpringType == SpringType::Angled ? pPrevSpring.frame() : pPrevSpring.refToDirection(pPrevSpring.direction());
}

std::string
BodySegment::nextName()
{
    return "segment" + std::to_string(sId);
}

void
BodySegment::addMotorNeuron(MotorNeuron* pMotor)
{
    mMotorNeurons.push_back(pMotor);
}

void
BodySegment::removeMotorNeuron(MotorNeuron* pMotor)
{
    mMotorNeurons.erase(std::remove(mMotorNeurons.begin(), mMotorNeurons.end(), pMotor), mMotorNeurons.end());
}

void
BodySegment::addSensorNeuron(SensorNeuron* pSensor)
{
    mSensorNeurons.push_back(pSensor);
}

void
BodySegment::removeSensorNeuron(SensorNeuron* pSensor)
{
    mSensorNeurons.erase(std::remove(mSensorNeurons.begin(), mSensorNeurons.end(), pSensor), mSensorNeurons.end());
}

void
BodySegment::moveMotorsAndSensors(BodySegment* pSegment)
{
    const std::vector<MotorNeuron*> motors = mMotorNeurons;
    const std::vector<SensorNeuron*> sensors = mSensorNeurons;

    for (MotorNeuron* motor : motors)
    {
        if (pSegment->springIndex(motor->mSpring) < 0) continue;

        removeMotorNeuron(motor);
        pSegment->addMotorNeuron(motor);
        motor->mBodySegment = pSegment;
    }
    for (SensorNeuron* sensor : sensors)
    {
        if (pSegment->springIndex(sensor->mSpring) < 0) continue;

        removeSensorNeuron(sensor);
        pSegment->addSensorNeuron(sensor);
        sensor->mBodySegment = pSegment;
    }
}

int
BodySegment::springIndex(const DirSpring* pSpring) const
{
    const auto entry = std::find(mSprings.begin(), mSprings.end(), pSpring);

    return entry != mSprings.end() ? static_cast<int>(entry - mSprings.begin()) : -1;
}

const DirSpring*
BodySegment::spring(unsigned int pSpringIndex) const
{
    return pSpringIndex < mSprings.size() ? mSprings[pSpringIndex] : nullptr;
}

DirSpring*
BodySegment::spring(unsigned int pSpringIndex)
{
    return pSpringIndex < mSprings.size() ? mSprings[pSpringIndex] : nullptr;
}

const MassPoint*
BodySegment::massPoint(unsigned int pMassPointIndex) const
{
    return const_cast<BodySegment*>(this)->massPoint(pMassPointIndex);
}

MassPoint*
BodySegment::massPoint(unsigned int pMassPointIndex)
{
    if (mSprings.empty() || pMassPointIndex > mSprings.size()) return nullptr;

    return pMassPointIndex == 0 ? mSprings[0]->massPoint1() : mSprings[pMassPointIndex - 1]->massPoint2();
}

void
BodySegment::fixRoot(bool pFixed)
{
    mRootFixed = pFixed;
    if (!mSprings.empty()) mSprings.front()->massPoint1()->setMass(mRootFixed ? 0.0f : mPointMass);
}

void
BodySegment::fixTip(bool pFixed)
{
    mTipFixed = pFixed;
    if (!mSprings.empty()) mSprings.back()->massPoint2()->setMass(mTipFixed ? 0.0f : mPointMass);
}

template<typename Function>
void
BodySegment::forSprings(int pSpringIndex, Function pFunction)
{
    if (pSpringIndex < 0)
    {
        for (DirSpring* spring : mSprings) pFunction(spring);
    }
    else if (pSpringIndex < static_cast<int>(mSprings.size())) pFunction(mSprings[pSpringIndex]);
}

void
BodySegment::setSpringType(int pSpringIndex, SpringType pSpringType)
{
    if (pSpringIndex < 0) mSpringType = pSpringType;

    for (size_t sI = 0; sI < mSprings.size(); ++sI)
    {
        const bool selected = pSpringIndex < 0 || sI == static_cast<size_t>(pSpringIndex);
        if (selected && mSprings[sI]->type() != pSpringType) replaceSpring(sI, pSpringType);
    }
}

void
BodySegment::replaceSpring(size_t pSpringIndex, SpringType pSpringType)
{
    DirSpring* oldSpring = mSprings[pSpringIndex];
    const bool spatial = oldSpring->space() == SimulationSpace::Spatial;

    // The next angled springs are relative to the frame of this spring, which is not the same for both types.
    std::vector<std::pair<AngleSpring*, Eigen::Matrix3f>> nextSprings;
    for (Spring* next : oldSpring->massPoint2()->springs())
    {
        AngleSpring* angleSpring = dynamic_cast<AngleSpring*>(next);
        if (spatial && angleSpring != nullptr && angleSpring->firstPrevSpring() == oldSpring) nextSprings.push_back({ angleSpring, angleSpring->worldRestFrame() });
    }

    AngleSpring* angleSpring = nullptr;
    DirSpring* newSpring;
    if (pSpringType == SpringType::Angled) newSpring = angleSpring = new AngleSpring(oldSpring->massPoint1(), oldSpring->massPoint2(), oldSpring->restLength(), oldSpring->stiffness(), oldSpring->restDir(), oldSpring->dirStiffness(), oldSpring->damping());
    else newSpring = new DirSpring(oldSpring->massPoint1(), oldSpring->massPoint2(), oldSpring->restLength(), oldSpring->stiffness(), oldSpring->restDir(), oldSpring->dirStiffness(), oldSpring->damping());

    newSpring->setSpace(oldSpring->space());
    if (spatial) newSpring->setRestDir(newSpring->prevFrame().transpose() * oldSpring->worldRestDir());
    newSpring->update();
    if (angleSpring != nullptr)
    {
        angleSpring->setTwistStiffness(mSpringTwistStiffness);
        angleSpring->resetTwist();
    }

    SpringSimulation::get().replaceSpring(oldSpring, newSpring);
    mSprings[pSpringIndex] = newSpring;
    for (MotorNeuron* motor : mMotorNeurons)
    {
        if (motor->mSpring == oldSpring) motor->mSpring = newSpring;
    }
    for (SensorNeuron* sensor : mSensorNeurons)
    {
        if (sensor->mSpring == oldSpring) sensor->mSpring = newSpring;
    }
    delete oldSpring;

    for (const auto& next : nextSprings) next.first->setWorldRestFrame(next.second);
}

void
BodySegment::setSpringLength(int pSpringIndex, float pSpringLength)
{
    if (pSpringIndex < 0) mSpringLength = pSpringLength;
    forSprings(pSpringIndex, [=](DirSpring* pSpring) { pSpring->setRestLength(pSpringLength); });
}

void
BodySegment::setSpringLengthStiffness(int pSpringIndex, float pSpringLengthStiffness)
{
    if (pSpringIndex < 0) mSpringLengthStiffness = pSpringLengthStiffness;
    forSprings(pSpringIndex, [=](DirSpring* pSpring) { pSpring->setStiffness(pSpringLengthStiffness); });
}

void
BodySegment::setSpringDirStiffness(int pSpringIndex, float pSpringDirStiffness)
{
    if (pSpringIndex < 0) mSpringDirStiffness = pSpringDirStiffness;
    forSprings(pSpringIndex, [=](DirSpring* pSpring) { pSpring->setDirStiffness(pSpringDirStiffness); });
}

void
BodySegment::setSpringTwistStiffness(int pSpringIndex, float pSpringTwistStiffness)
{
    if (pSpringIndex < 0) mSpringTwistStiffness = pSpringTwistStiffness;
    forSprings(pSpringIndex, [=](DirSpring* pSpring)
    {
        if (AngleSpring* spring = dynamic_cast<AngleSpring*>(pSpring)) spring->setTwistStiffness(pSpringTwistStiffness);
    });
}

void
BodySegment::setSpringDamping(int pSpringIndex, float pSpringDamping)
{
    if (pSpringIndex < 0) mSpringDamping = pSpringDamping;
    forSprings(pSpringIndex, [=](DirSpring* pSpring) { pSpring->setDamping(pSpringDamping); });
}

void
BodySegment::setPointMass(int pPointIndex, float pPointMass)
{
    if (pPointIndex < 0)
    {
        mPointMass = pPointMass;
        for (unsigned int pI = 0; massPoint(pI) != nullptr; ++pI) massPoint(pI)->setMass(pPointMass);
    }
    else if (massPoint(pPointIndex) != nullptr) massPoint(pPointIndex)->setMass(pPointMass);
}

void
BodySegment::setWidth(int pWidthIndex, float pWidth)
{
    if (pWidthIndex >= 0 && pWidthIndex < static_cast<int>(mWidthProfile.size())) mWidthProfile[pWidthIndex] = pWidth;
    else
    {
        mWidth = pWidth;
        mWidthProfile.assign(mWidthProfile.size(), pWidth);
    }
}

void
BodySegment::setWidthProfile(const std::vector<float>& pWidthProfile)
{
    if (pWidthProfile.empty()) return;

    for (size_t wI = 0; wI < mWidthProfile.size(); ++wI) mWidthProfile[wI] = pWidthProfile[std::min(wI, pWidthProfile.size() - 1)];
}

void
BodySegment::setDir(int pSpringIndex, const Vectorf<3>& pDir)
{
    forSprings(pSpringIndex, [&](DirSpring* pSpring) { pSpring->setRestDir(pDir); });
}

void
BodySegment::addDir(int pSpringIndex, const Vectorf<3>& pDir)
{
    forSprings(pSpringIndex, [&](DirSpring* pSpring) { pSpring->setRestDir(pSpring->restDir() + pDir); });
}

void
BodySegment::extend(const Vectorf<3>& pDirection, float pWidth)
{
    extend(pDirection, mPointMass, mSpringLengthStiffness, mSpringDirStiffness, mSpringDamping, pWidth);
}

void
BodySegment::extend(const Vectorf<3>& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringDirStiffness, float pSpringDamping, float pWidth)
{
    MassPoint* massPoint1;
    Vectorf<3> direction = pDirection;

    if (mSprings.empty()) massPoint1 = new MassPoint(mRootFixed ? 0.0f : mPointMass, mRootPosition);
    else
    {
        const DirSpring* prevSpring = mSprings.back();

        massPoint1 = mSprings.back()->massPoint2();
        if (mTipFixed) massPoint1->setMass(mPointMass);
        direction = frameForNewSpring(*prevSpring) * pDirection;
    }

    MassPoint* massPoint2 = new MassPoint(mTipFixed ? 0.0f : pPointMass, massPoint1->position() + direction);

    if (mSpringType == SpringType::Angled)
    {
        AngleSpring* spring = new AngleSpring(massPoint1, massPoint2, pDirection.norm(), pSpringLengthStiffness, pDirection, pSpringDirStiffness, pSpringDamping);
        spring->setTwistStiffness(mSpringTwistStiffness);
        mSprings.push_back(spring);
    }
    else mSprings.push_back(new DirSpring(massPoint1, massPoint2, pDirection.norm(), pSpringLengthStiffness, pDirection, pSpringDirStiffness, pSpringDamping));
    mWidthProfile.push_back(pWidth < 0.0f ? mWidth : pWidth);
    SpringSimulation::get().addSpring(mSprings.back());
}

void
BodySegment::shorten()
{
    if (mSprings.empty()) return;

    const int lastPointIndex = static_cast<int>(mSprings.size());

    if (lastPointIndex == 1)
    {
        // nothing will be left that other segments could be attached to
        mRootPosition = mSprings[0]->massPoint1()->position();
        mBodyNode->detach();
    }
    else
    {
        const std::vector<BodyNode*> nextNodes = mBodyNode->nextNodes();

        for (BodyNode* node : nextNodes)
        {
            if (node->attachmentIndex() == lastPointIndex) mBodyNode->detach(node);
        }
    }

    DirSpring* lastSpring = mSprings.back();
    const std::vector<MotorNeuron*> motors = mMotorNeurons;
    const std::vector<SensorNeuron*> sensors = mSensorNeurons;

    for (MotorNeuron* motor : motors)
    {
        if (motor->spring() == lastSpring) delete motor;
    }
    for (SensorNeuron* sensor : sensors)
    {
        if (sensor->spring() == lastSpring) delete sensor;
    }

    mSprings.pop_back();
    mWidthProfile.pop_back();
    SpringSimulation::get().removeSpring(lastSpring);
    delete lastSpring;

    if (mTipFixed) fixTip(true);
}

BodySegment*
BodySegment::fracture(int pPointIndex)
{
    return fracture(pPointIndex, nextName());
}

BodySegment*
BodySegment::fracture(int pPointIndex, const std::string& pName)
{
    if (pPointIndex <= 0 || pPointIndex >= static_cast<int>(mSprings.size())) return nullptr;

    BodyNode::moveSpring(mSprings[pPointIndex], new MassPoint(*massPoint(pPointIndex)), true);

    const std::vector<DirSpring*> springs(mSprings.begin() + pPointIndex, mSprings.end());
    const std::vector<float> widthProfile(mWidthProfile.begin() + pPointIndex, mWidthProfile.end());
    mSprings.resize(pPointIndex);
    mWidthProfile.resize(pPointIndex + 1);

    BodySegment* segment = new BodySegment(pName, springs, widthProfile);
    segment->mSpringType = mSpringType;
    segment->mSpringLength = mSpringLength;
    segment->mPointMass = mPointMass;
    segment->mSpringLengthStiffness = mSpringLengthStiffness;
    segment->mSpringDirStiffness = mSpringDirStiffness;
    segment->mSpringTwistStiffness = mSpringTwistStiffness;
    segment->mSpringDamping = mSpringDamping;
    segment->mTipFixed = mTipFixed;
    mTipFixed = false;
    moveMotorsAndSensors(segment);

    // segments that are attached at the splitting point stay with the first part
    mBodyNode->moveNextNodes(segment->mBodyNode, pPointIndex + 1, -pPointIndex);

    return segment;
}

void
BodySegment::join(BodySegment* pSegment)
{
    if (pSegment->mSprings.empty() || mBodyNode->isBelow(pSegment->mBodyNode)) return;

    BodyNode* node = pSegment->mBodyNode;
    if (node->mPreviousNode != nullptr) node->mPreviousNode->detach(node);

    const int springCount = static_cast<int>(mSprings.size());

    if (springCount > 0)
    {
        if (mTipFixed) fixTip(false);
        node->moveRoot(mSprings.back()->massPoint2(), true);
        mWidthProfile.insert(mWidthProfile.end(), pSegment->mWidthProfile.begin() + 1, pSegment->mWidthProfile.end());
    }
    else
    {
        mRootFixed = pSegment->mRootFixed;
        mWidthProfile = pSegment->mWidthProfile;
    }

    mSprings.insert(mSprings.end(), pSegment->mSprings.begin(), pSegment->mSprings.end());
    pSegment->mSprings.clear();
    pSegment->moveMotorsAndSensors(this);
    node->moveNextNodes(mBodyNode, 0, springCount);

    mSpringType = pSegment->mSpringType;
    mSpringLength = pSegment->mSpringLength;
    mPointMass = pSegment->mPointMass;
    mSpringLengthStiffness = pSegment->mSpringLengthStiffness;
    mSpringDirStiffness = pSegment->mSpringDirStiffness;
    mSpringTwistStiffness = pSegment->mSpringTwistStiffness;
    mSpringDamping = pSegment->mSpringDamping;
    mTipFixed = pSegment->mTipFixed;

    delete pSegment;
}

void
BodySegment::append(BodySegment* pSegment)
{
    mBodyNode->append(pSegment->mBodyNode);
}

void
BodySegment::attach(BodySegment* pSegment)
{
    mBodyNode->attach(pSegment->mBodyNode);
}

void
BodySegment::attach(BodySegment* pSegment, int pPointIndex)
{
    mBodyNode->attach(pSegment->mBodyNode, pPointIndex);
}

void
BodySegment::detach(BodySegment* pSegment)
{
    mBodyNode->detach(pSegment->mBodyNode);
}

void
BodySegment::detach()
{
    mBodyNode->detach();
}
