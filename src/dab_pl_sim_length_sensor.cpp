/** \file dab_pl_sim_length_sensor.cpp
*/

#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_dir_spring.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

LengthSensor::LengthSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinLength(0.0f)
, mMaxLength(0.0f)
{}

LengthSensor::LengthSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring)
: SensorNeuron(pName, pNeuron, pSpring)
, mMinLength(0.0f)
, mMaxLength(0.0f)
{}

void
LengthSensor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr) return;
    if (mMinLength == mMaxLength) return;

    const float difference = mSpring->restLength() - mSpring->length();
    const float value = (difference - mMinLength) / (mMaxLength - mMinLength);

    setNeuralActivity(std::max(0.0f, std::min(value, 1.0f)));
}

LengthSensor::operator std::string() const
{
    return "LengthSensor\n" + SensorNeuron::operator std::string() +
        "minLength : " + std::to_string(mMinLength) + "\n"
        "maxLength : " + std::to_string(mMaxLength) + "\n";
}
