/** \file dab_pl_sim_length_motor.cpp
*/

#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_dir_spring.h"

using namespace dab;
using namespace dab::pl;

LengthMotor::LengthMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: MotorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinLength(0.0f)
, mMaxLength(0.0f)
{}

void
LengthMotor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr || mEffectScale <= 0.0f) return;
    if (mMinLength == mMaxLength) return;

    const float oldLength = mSpring->restLength();
    const float newLength = mMinLength + (mMaxLength - mMinLength) * limitedActivity();

    mSpring->setRestLength(oldLength + (newLength - oldLength) * mEffectScale);
}

LengthMotor::operator std::string() const
{
    return "LengthMotor\n" + MotorNeuron::operator std::string() +
        "minLength : " + std::to_string(mMinLength) + "\n"
        "maxLength : " + std::to_string(mMaxLength) + "\n";
}
