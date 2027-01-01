/** \file dab_pl_sim_angle_motor.cpp
*/

#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_spring.h"

#include <sstream>

using namespace dab;
using namespace dab::pl;

AngleMotor::AngleMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: MotorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinAngles(Vectorf<3>::Zero())
, mMaxAngles(Vectorf<3>::Zero())
{}

void
AngleMotor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr || mEffectScale <= 0.0f) return;

    AngleSpring* spring = dynamic_cast<AngleSpring*>(mSpring);
    if (spring == nullptr) return;

    const float activity = limitedActivity();
    Vectorf<3> restAngles = spring->restAngles();

    for (int a = 0; a < 3; ++a)
    {
        if (mMinAngles[a] == mMaxAngles[a]) continue;

        const float newValue = mMinAngles[a] + (mMaxAngles[a] - mMinAngles[a]) * activity;
        restAngles[a] += MathTools::wrapAngle(newValue - restAngles[a]) * mEffectScale; // the short way
    }

    spring->setRestAngles(restAngles);
}

AngleMotor::operator std::string() const
{
    std::ostringstream stream;
    stream << "AngleMotor\n" << MotorNeuron::operator std::string()
        << "minAngles : " << mMinAngles.transpose() << "\n"
        << "maxAngles : " << mMaxAngles.transpose() << "\n";

    return stream.str();
}
