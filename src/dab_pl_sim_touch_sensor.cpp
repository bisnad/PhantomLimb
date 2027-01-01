/** \file dab_pl_sim_touch_sensor.cpp
*/

#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_mass_point.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

TouchSensor::TouchSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinTouch(0.0f)
, mMaxTouch(1.0f)
{}

TouchSensor::TouchSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring)
: SensorNeuron(pName, pNeuron, pSpring)
, mMinTouch(0.0f)
, mMaxTouch(1.0f)
{}

void
TouchSensor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr) return;
    if (mMinTouch == mMaxTouch) return;

    const float value = (mSpring->massPoint2()->touch() - mMinTouch) / (mMaxTouch - mMinTouch);

    setNeuralActivity(std::max(0.0f, std::min(value, 1.0f)));
}

TouchSensor::operator std::string() const
{
    return "TouchSensor\n" + SensorNeuron::operator std::string() +
        "minTouch : " + std::to_string(mMinTouch) + "\n"
        "maxTouch : " + std::to_string(mMaxTouch) + "\n";
}
