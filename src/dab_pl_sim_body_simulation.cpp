/** \file dab_pl_sim_body_simulation.cpp
 */

#include "dab_pl_sim_body_simulation.h"

using namespace dab;
using namespace dab::pl;

BodySegment*
BodySimulation::bodySegment(unsigned int pSegmentIndex) const
{
    return pSegmentIndex < bodySegments().size() ? bodySegments()[pSegmentIndex] : nullptr;
}

int
BodySimulation::bodySegmentIndex(const std::string& pName) const
{
    const std::vector<BodySegment*>& segments = bodySegments();

    for (size_t sI = 0; sI < segments.size(); ++sI)
    {
        if (segments[sI]->name() == pName) return static_cast<int>(sI);
    }

    return -1;
}

std::vector<const Neuron*>
BodySimulation::usedNeurons() const
{
    std::vector<const Neuron*> neurons;

    for (const MotorNeuron* motor : motorNeurons())
    {
        if (motor->neuron() != nullptr) neurons.push_back(motor->neuron());
    }
    for (const SensorNeuron* sensor : sensorNeurons())
    {
        if (sensor->neuron() != nullptr) neurons.push_back(sensor->neuron());
    }

    return neurons;
}

void
BodySimulation::updateSensors()
{
    for (SensorNeuron* sensor : sensorNeurons()) sensor->update();
}

void
BodySimulation::updateMotors()
{
    for (MotorNeuron* motor : motorNeurons()) motor->update();
}

void
BodySimulation::removeBodySegments()
{
    while (!bodySegments().empty()) delete bodySegments().front();
}

void
BodySimulation::removeMotorNeurons()
{
    while (!motorNeurons().empty()) delete motorNeurons().back();
}

void
BodySimulation::removeSensorNeurons()
{
    const std::vector<SensorNeuron*> sensors = sensorNeurons();

    for (SensorNeuron* sensor : sensors)
    {
        if (sensor->name().compare(0, 8, "Skeleton") != 0) delete sensor;
    }
}

void
BodySimulation::removeNeuron(const Neuron* pNeuron)
{
    const std::vector<MotorNeuron*> motors = motorNeurons();
    const std::vector<SensorNeuron*> sensors = sensorNeurons();

    for (MotorNeuron* motor : motors)
    {
        if (motor->neuron() == pNeuron) delete motor;
    }
    for (SensorNeuron* sensor : sensors)
    {
        if (sensor->neuron() == pNeuron) delete sensor;
    }
}
