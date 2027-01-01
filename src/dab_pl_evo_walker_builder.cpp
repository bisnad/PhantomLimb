/** \file dab_pl_evo_walker_builder.cpp
*/

#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_math_tools.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_spring.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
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

float side(int pLeg) { return pLeg % 2 == 0 ? 1.0f : -1.0f; }

/// Neighbouring legs belong to different groups.
int group(int pLeg) { return (pLeg / 2 + pLeg % 2) % 2; }

std::string legName(const std::string& pPrefix, int pLeg) { return pPrefix + "segment" + std::to_string(pLeg + 1); }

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
        const BodySegment* leg = BodySimulation::get().bodySegment(legName(pPrefix, legIndex));
        if (leg == nullptr || leg->springs().size() != 2 || leg->spring(0)->type() != SpringType::Angled || leg->spring(1)->type() != SpringType::Angled)
        {
            throw EvolutionException("this gait needs the body of the walker");
        }
    }

    std::vector<Neuron*> gaitNeurons;
    for (int groupIndex = 0; groupIndex < 2; ++groupIndex)
    {
        const std::string index = std::to_string(groupIndex);
        const float start = 0.5f * groupIndex; // the groups take turns
        Neuron* clock = new Neuron(pPrefix + "clockNeuron" + index, start, 0.0f, 1.0f, 1.0f / pSettings.mPeriod, 0.0f, 1.0f, 1.0f, 0);
        Neuron* lift = new Neuron(pPrefix + "liftNeuron" + index, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f / pSettings.mLiftDuration, 1.0f, 0.0f, 0);
        clock->connect(lift, 1.0f, 0);
        gaitNeurons.push_back(clock);
        gaitNeurons.push_back(lift);
    }

    for (int legIndex = 0; legIndex < sLegCount; ++legIndex)
    {
        const std::string name = legName(pPrefix, legIndex);
        const std::string index = std::to_string(group(legIndex));
        const BodySegment* leg = BodySimulation::get().bodySegment(name);
        const AngleSpring* hip = dynamic_cast<const AngleSpring*>(leg->spring(0));
        const AngleSpring* knee = dynamic_cast<const AngleSpring*>(leg->spring(1));

        AngleMotor* swing = new AngleMotor(name + "_swingMotor", pPrefix + "clockNeuron" + index, name, 0);
        swing->setMinAngles(restAngles(hip, legDirection(legIndex, 0, pSettings.mSwingAngle, 0.0f)));
        swing->setMaxAngles(restAngles(hip, legDirection(legIndex, 0, -pSettings.mSwingAngle, 0.0f)));
        swing->setEffectScale(pSettings.mMotorSpeed);

        AngleMotor* lift = new AngleMotor(name + "_liftMotor", pPrefix + "liftNeuron" + index, name, 1);
        lift->setMinAngles(restAngles(knee, legDirection(legIndex, 1, 0.0f, 0.0f)));
        lift->setMaxAngles(restAngles(knee, legDirection(legIndex, 1, 0.0f, pSettings.mLiftAngle)));
        lift->setEffectScale(pSettings.mMotorSpeed);

        // sends signals as long as the foot stands on the ground
        Neuron* touch = new Neuron(name + "_touchNeuron", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
        new TouchSensor(name + "_touchSensor", touch->name(), name, 1);
        for (Neuron* neuron : gaitNeurons) touch->connect(neuron, 0.0f, 0);
    }
}
