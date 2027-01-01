/** \file dab_pl_sim_dir_sensor.cpp
*/

#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"

#include <algorithm>
#include <sstream>

using namespace dab;
using namespace dab::pl;

DirSensor::DirSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinDir(Vectorf<3>::Zero())
, mMaxDir(Vectorf<3>::Zero())
{}

DirSensor::DirSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring)
: SensorNeuron(pName, pNeuron, pSpring)
, mMinDir(Vectorf<3>::Zero())
, mMaxDir(Vectorf<3>::Zero())
{}

void
DirSensor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr) return;

    const Vectorf<3> difference = mSpring->restDir() - mSpring->localDir();
    float sensorValue = 0.0f;

    for (int d = 0; d < 3; ++d)
    {
        if (mMinDir[d] == mMaxDir[d]) continue;

        const float value = (difference[d] - mMinDir[d]) / (mMaxDir[d] - mMinDir[d]);
        sensorValue += std::max(0.0f, std::min(value, 1.0f));
    }

    setNeuralActivity(std::min(sensorValue, 1.0f));
}

DirSensor::operator std::string() const
{
    std::ostringstream stream;
    stream << "DirSensor\n" << SensorNeuron::operator std::string()
        << "minDir : " << mMinDir.transpose() << "\n"
        << "maxDir : " << mMaxDir.transpose() << "\n";

    return stream.str();
}
