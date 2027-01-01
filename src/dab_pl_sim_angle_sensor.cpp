/** \file dab_pl_sim_angle_sensor.cpp
*/

#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_angle_spring.h"

#include <algorithm>
#include <sstream>

using namespace dab;
using namespace dab::pl;

AngleSensor::AngleSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinAngles(Vectorf<3>::Zero())
, mMaxAngles(Vectorf<3>::Zero())
{}

AngleSensor::AngleSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring)
: SensorNeuron(pName, pNeuron, pSpring)
, mMinAngles(Vectorf<3>::Zero())
, mMaxAngles(Vectorf<3>::Zero())
{}

void
AngleSensor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr) return;

    const AngleSpring* spring = dynamic_cast<const AngleSpring*>(mSpring);
    if (spring == nullptr) return;

    const Vectorf<3> difference = -spring->relAngles();
    float sensorValue = 0.0f;

    for (int a = 0; a < 3; ++a)
    {
        if (mMinAngles[a] == mMaxAngles[a]) continue;

        const float value = (difference[a] - mMinAngles[a]) / (mMaxAngles[a] - mMinAngles[a]);
        sensorValue += std::max(0.0f, std::min(value, 1.0f));
    }

    setNeuralActivity(std::min(sensorValue, 1.0f));
}

AngleSensor::operator std::string() const
{
    std::ostringstream stream;
    stream << "AngleSensor\n" << SensorNeuron::operator std::string()
        << "minAngles : " << mMinAngles.transpose() << "\n"
        << "maxAngles : " << mMaxAngles.transpose() << "\n";

    return stream.str();
}
