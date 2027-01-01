/** \file dab_pl_evo_walker_builder.cpp
*/

#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_math_tools.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_spring.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_touch_sensor.h"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

const int sLegCount = 6;
const int sAntennaCount = 2;

float side(int pLeg) { return pLeg % 2 == 0 ? 1.0f : -1.0f; }

/// Neighbouring legs belong to different groups.
int group(int pLeg) { return (pLeg / 2 + pLeg % 2) % 2; }

/// The neuron that moves this leg, together with the other legs of its group on the same side.
std::string
gaitNeuronName(const std::string& pPrefix, int pLeg, const std::string& pKind)
{
    return pPrefix + (side(pLeg) > 0.0f ? "right" : "left") + pKind + "Neuron" + std::to_string(group(pLeg));
}

std::string legName(const std::string& pPrefix, int pLeg) { return pPrefix + "segment" + std::to_string(pLeg + 1); }

std::string antennaName(const std::string& pPrefix, int pAntenna) { return pPrefix + "antenna" + std::to_string(pAntenna + 1); }

/// Whether the segment has two angled springs, like the legs and antennae.
bool
isLimb(const BodySegment* pSegment)
{
    return pSegment != nullptr && pSegment->springs().size() == 2 && pSegment->spring(0)->type() == SpringType::Angled && pSegment->spring(1)->type() == SpringType::Angled;
}

/// Feels what touches the end of a limb. The neuron sends signals as long as this lasts.
void
addTouchSensor(const std::string& pSegmentName, const std::vector<Neuron*>& pTargets)
{
    Neuron* touch = new Neuron(pSegmentName + "_touchNeuron", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    new TouchSensor(pSegmentName + "_touchSensor", touch->name(), pSegmentName, 1);
    for (Neuron* target : pTargets) touch->connect(target, 0.0f, 0); // no effect at first
}

/// The first part of a leg points outward and slightly down, and the second one stands on the ground.
Vectorf<3>
legDirection(int pLeg, int pSpring, float pSwing, float pLift)
{
    const float angle = pSpring == 0 ? 0.3f : 1.3f - pLift; // below the horizontal plane
    return Vectorf<3>(std::sin(pSwing) * std::cos(angle), -std::sin(angle), side(pLeg) * std::cos(pSwing) * std::cos(angle));
}

/// Angles of a spring that would bring it to this direction.
Vectorf<3>
restAngles(const AngleSpring* pSpring, const Vectorf<3>& pDirection)
{
    const Vectorf<3> direction = pSpring->prevFrame().transpose() * pDirection;
    return Vectorf<3>(std::atan2(direction.y(), direction.x()), std::asin(std::max(-1.0f, std::min(direction.z(), 1.0f))), pSpring->restTwist());
}

} // namespace

void
WalkerBuilder::buildBody(const std::string& pPrefix, float pGroundHeight, const WalkerSettings& pSettings)
{
    const float length = pSettings.mSpringLength;
    const float legHeight = -(legDirection(0, 0, 0.0f, 0.0f) + legDirection(0, 1, 0.0f, 0.0f)).y() * length;
    const SpringType type = SpringType::Angled;

    const Vectorf<3> forward(length, 0.0f, 0.0f);
    BodySegment* trunk = new BodySegment(pPrefix + "segment0", Vectorf<3>(-2.0f * length, pGroundHeight + legHeight, 0.0f), forward, 2.0f, 3.0f);
    for (const float width : { 3.0f, 3.0f, 1.5f }) trunk->extend(forward, width);
    trunk->setSpringType(-1, type);

    for (int legIndex = 0; legIndex < sLegCount; ++legIndex)
    {
        BodySegment* leg = new BodySegment(legName(pPrefix, legIndex), trunk, 1 + legIndex / 2, legDirection(legIndex, 0, 0.0f, 0.0f) * length, 2.5f, 2.0f);
        leg->setSpringType(-1, type);

        const Eigen::Matrix3f frame = leg->spring(0)->frame();
        leg->extend(frame.transpose() * legDirection(legIndex, 1, 0.0f, 0.0f) * length, 1.0f);
        leg->setSpringType(-1, type);
        leg->setSpringDirStiffness(-1, pSettings.mStiffness);
        leg->setSpringTwistStiffness(-1, pSettings.mStiffness);
    }
    trunk->setSpringDirStiffness(-1, pSettings.mStiffness);
    trunk->setSpringTwistStiffness(-1, pSettings.mStiffness);
    trunk->massPoint(0)->setMass(pSettings.mRearMass);
    trunk->massPoint(4)->setMass(pSettings.mFrontMass);

    for (int antennaIndex = 0; antennaIndex < sAntennaCount; ++antennaIndex)
    {
        // wider than the legs, so that they also feel a wall at the side first
        const Vectorf<3> direction = Vectorf<3>(0.7f, 0.25f, 0.7f * side(antennaIndex)).normalized() * length;
        BodySegment* antenna = new BodySegment(antennaName(pPrefix, antennaIndex), trunk, 4, direction, 0.6f, 0.5f);
        antenna->setSpringType(-1, type);
        antenna->extend(Vectorf<3>(length, 0.0f, 0.0f), 0.4f); // straight on
        antenna->setSpringType(-1, type);
        antenna->setSpringDirStiffness(-1, pSettings.mAntennaStiffness);
        antenna->setSpringTwistStiffness(-1, pSettings.mAntennaStiffness);
        for (int pointIndex = 1; pointIndex <= 2; ++pointIndex) antenna->massPoint(pointIndex)->setMass(pSettings.mAntennaMass);
    }
}

Boundary
WalkerBuilder::box(const std::string& pName, float pGroundHeight, float pSize)
{
    const float side = 0.5f * pSize;
    const float top = pGroundHeight + 0.25f * pSize;
    Boundary box(pName, { Vectorf<2>(-side, pGroundHeight), Vectorf<2>(side, pGroundHeight), Vectorf<2>(side, top), Vectorf<2>(-side, top) });
    box.setDepth(-side, side);
    box.setFriction(0.8f); // as the ground

    return box;
}

void
WalkerBuilder::buildGait(const std::string& pPrefix, const WalkerSettings& pSettings)
{
    for (int legIndex = 0; legIndex < sLegCount; ++legIndex)
    {
        if (!isLimb(BodySimulation::get().bodySegment(legName(pPrefix, legIndex)))) throw EvolutionException("this gait needs the body of the walker");
    }
    for (int antennaIndex = 0; antennaIndex < sAntennaCount; ++antennaIndex)
    {
        if (!isLimb(BodySimulation::get().bodySegment(antennaName(pPrefix, antennaIndex)))) throw EvolutionException("this gait needs the antennae of the walker");
    }

    std::vector<Neuron*> gaitNeurons;
    for (int legIndex = 0; legIndex < 4; ++legIndex) // one leg for each group and side
    {
        const float start = 0.5f * group(legIndex); // the groups take turns
        Neuron* clock = new Neuron(gaitNeuronName(pPrefix, legIndex, "Clock"), start, 0.0f, 1.0f, 1.0f / pSettings.mPeriod, 0.0f, 1.0f, 1.0f, 0);
        Neuron* lift = new Neuron(gaitNeuronName(pPrefix, legIndex, "Lift"), 0.0f, 0.0f, 1.0f, 0.0f, 1.0f / pSettings.mLiftDuration, 1.0f, 0.0f, 0);
        clock->connect(lift, 1.0f, 0);
        gaitNeurons.push_back(clock);
        gaitNeurons.push_back(lift);
    }

    for (int legIndex = 0; legIndex < sLegCount; ++legIndex)
    {
        const std::string name = legName(pPrefix, legIndex);
        const BodySegment* leg = BodySimulation::get().bodySegment(name);
        const AngleSpring* hip = dynamic_cast<const AngleSpring*>(leg->spring(0));
        const AngleSpring* knee = dynamic_cast<const AngleSpring*>(leg->spring(1));

        AngleMotor* swing = new AngleMotor(name + "_swingMotor", gaitNeuronName(pPrefix, legIndex, "Clock"), name, 0);
        swing->setMinAngles(restAngles(hip, legDirection(legIndex, 0, pSettings.mSwingAngle, 0.0f)));
        swing->setMaxAngles(restAngles(hip, legDirection(legIndex, 0, -pSettings.mSwingAngle, 0.0f)));
        swing->setEffectScale(pSettings.mMotorSpeed);

        AngleMotor* lift = new AngleMotor(name + "_liftMotor", gaitNeuronName(pPrefix, legIndex, "Lift"), name, 1);
        lift->setMinAngles(restAngles(knee, legDirection(legIndex, 1, 0.0f, 0.0f)));
        lift->setMaxAngles(restAngles(knee, legDirection(legIndex, 1, 0.0f, pSettings.mLiftAngle)));
        lift->setEffectScale(pSettings.mMotorSpeed);

        addTouchSensor(name, gaitNeurons);
    }
    for (int antennaIndex = 0; antennaIndex < sAntennaCount; ++antennaIndex) addTouchSensor(antennaName(pPrefix, antennaIndex), gaitNeurons);
}
