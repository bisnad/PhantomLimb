/** \file dab_pl_evo_genotype.cpp
*/

#include "dab_pl_evo_genotype.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_random.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neuron.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

// values of the original software

const float sProbability = 0.05f;

const std::vector<GeneRange> sNeuronRanges = {
    { "activity", 0.0f, 1.0f, sProbability, 0.2f },
    { "minActivity", 0.0f, 1.0f, sProbability, 0.2f },
    { "maxActivity", 0.0f, 1.0f, sProbability, 0.2f },
    { "gain", 0.0f, 0.1f, sProbability, 0.1f },
    { "decay", 0.0f, 1.0f, sProbability, 0.2f },
    { "fireThreshold", 0.0f, 1.0f, sProbability, 0.2f },
    { "fireDecay", 0.0f, 1.0f, sProbability, 0.2f },
    { "refractoryPeriod", 0.0f, 10.0f, sProbability, 1.0f, true } };

const std::vector<GeneRange> sConnectionRanges = {
    { "scale", -2.0f, 2.0f, sProbability, 0.4f },
    { "delay", 0.0f, 10.0f, sProbability, 1.0f, true } };

/// The creature can only be bent out of its plane if it is not flat.
std::vector<GeneRange>
directionRanges(bool pFlat)
{
    std::vector<GeneRange> ranges;
    for (const std::string name : { "min", "max" })
    {
        for (const std::string axis : { "X", "Y", "Z" })
        {
            const float limit = pFlat && axis == "Z" ? 0.0f : 1.0f;
            ranges.push_back({ name + axis, -limit, limit, sProbability, 0.1f });
        }
    }

    return ranges;
}

/// In radians. A flat creature can only be bent within its plane.
std::vector<GeneRange>
angleRanges(bool pFlat, float pAngle1, float pAngle2, float pTwist)
{
    std::vector<GeneRange> ranges;
    for (const std::string name : { "min", "max" })
    {
        ranges.push_back({ name + "Angle1", -pAngle1, pAngle1, sProbability, 0.1f });
        ranges.push_back({ name + "Angle2", pFlat ? 0.0f : -pAngle2, pFlat ? 0.0f : pAngle2, sProbability, 0.1f });
        ranges.push_back({ name + "Twist", pFlat ? 0.0f : -pTwist, pFlat ? 0.0f : pTwist, sProbability, 0.1f });
    }

    return ranges;
}

std::vector<GeneRange> angleMotorRanges(bool pFlat) { return angleRanges(pFlat, 1.5f, 1.5f, 1.5f); }
std::vector<GeneRange> angleSensorRanges(bool pFlat) { return angleRanges(pFlat, 1.0f, 1.0f, 1.0f); }

std::vector<GeneRange>
lengthRanges(float pMin, float pMax)
{
    return { { "minLength", pMin, pMax, sProbability, 0.1f }, { "maxLength", pMin, pMax, sProbability, 0.1f } };
}

const std::vector<GeneRange> sLengthMotorRanges = lengthRanges(0.5f, 1.5f);
const std::vector<GeneRange> sLengthSensorRanges = lengthRanges(-0.5f, 0.5f); // a difference in length

const std::vector<GeneRange> sTouchSensorRanges = { { "minTouch", 0.0f, 1.0f, sProbability, 0.1f }, { "maxTouch", 0.0f, 1.0f, sProbability, 0.1f } };

/// Also for angles.
std::vector<float>
directionValues(const Vectorf<3>& pMin, const Vectorf<3>& pMax)
{
    return { pMin.x(), pMin.y(), pMin.z(), pMax.x(), pMax.y(), pMax.z() };
}

/// -1 stands for none.
GeneRange
indexRange(const std::string& pName, size_t pCount)
{
    return GeneRange(pName, -1.0f, static_cast<float>(pCount) - 1.0f, sProbability, 10.0f, true);
}

int
size(int pSize, size_t pSpringCount, int pCountPerSpring)
{
    return pSize >= 0 ? pSize : static_cast<int>(pSpringCount) * pCountPerSpring;
}

} // namespace

Genotype
Genotype::existingNetwork(const Creature& pCreature)
{
    Genotype genotype;

    for (const Neuron* neuron : pCreature.neurons())
    {
        genotype.neurons().add({ neuron->name(), sNeuronRanges }, { neuron->activity(), neuron->minActivity(), neuron->maxActivity(), neuron->gain(), neuron->decay(),
            neuron->fireThreshold(), neuron->fireDecay(), static_cast<float>(neuron->refractoryPeriod()) });
    }

    for (const NeuralConnection* connection : pCreature.connections())
    {
        genotype.connections().add({ connection->name(), sConnectionRanges }, { connection->scale(), static_cast<float>(connection->delay()) });
    }

    const std::vector<GeneRange> dirRanges = directionRanges(pCreature.isFlat());

    for (const SensorNeuron* sensor : pCreature.sensors())
    {
        if (const DirSensor* dirSensor = dynamic_cast<const DirSensor*>(sensor))
        {
            genotype.sensors().add({ sensor->name(), dirRanges }, directionValues(dirSensor->minDirection(), dirSensor->maxDirection()));
        }
        else if (const AngleSensor* angleSensor = dynamic_cast<const AngleSensor*>(sensor))
        {
            genotype.sensors().add({ sensor->name(), angleSensorRanges(pCreature.isFlat()) }, directionValues(angleSensor->minAngles(), angleSensor->maxAngles()));
        }
        else if (const LengthSensor* lengthSensor = dynamic_cast<const LengthSensor*>(sensor))
        {
            const float length = pCreature.restLength(sensor->spring());
            genotype.sensors().add({ sensor->name(), sLengthSensorRanges }, { lengthSensor->minLength() / length, lengthSensor->maxLength() / length });
        }
        else if (const TouchSensor* touchSensor = dynamic_cast<const TouchSensor*>(sensor))
        {
            genotype.sensors().add({ sensor->name(), sTouchSensorRanges }, { touchSensor->minTouch(), touchSensor->maxTouch() });
        }
    }

    for (const MotorNeuron* motor : pCreature.motors())
    {
        if (const DirMotor* dirMotor = dynamic_cast<const DirMotor*>(motor))
        {
            genotype.motors().add({ motor->name(), dirRanges }, directionValues(dirMotor->minDirection(), dirMotor->maxDirection()));
        }
        else if (const AngleMotor* angleMotor = dynamic_cast<const AngleMotor*>(motor))
        {
            const Vectorf<3> restAngles = pCreature.restAngles(motor->spring());
            genotype.motors().add({ motor->name(), angleMotorRanges(pCreature.isFlat()) }, directionValues(angleMotor->minAngles() - restAngles, angleMotor->maxAngles() - restAngles));
        }
        else if (const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>(motor))
        {
            const float length = pCreature.restLength(motor->spring());
            genotype.motors().add({ motor->name(), sLengthMotorRanges }, { lengthMotor->minLength() / length, lengthMotor->maxLength() / length });
        }
    }

    return genotype;
}

Genotype
Genotype::newNetwork(const Creature& pCreature, RandomGenerator& pRandom, const NetworkSize& pSize, const std::vector<std::string>& pInputNeurons)
{
    Genotype genotype;
    genotype.mKind = Kind::NewNetwork;
    genotype.mInputNeurons = pInputNeurons;

    const std::vector<DirSpring*> springs = pCreature.springs();
    const size_t springCount = springs.size();
    const bool hasAngleSprings = std::any_of(springs.begin(), springs.end(), [](const DirSpring* pSpring) { return pSpring->type() == SpringType::Angled; });
    const int neuronCount = size(pSize.mNeurons, springCount, 2);

    const auto add = [&](Chromosome& pChromosome, const std::string& pName, int pCount, const std::vector<GeneRange>& pRanges)
    {
        std::vector<float> values;
        for (const GeneRange& range : pRanges) values.push_back(range.mMin);
        for (int i = 0; i < pCount; ++i) pChromosome.add({ pCreature.namePrefix() + pName + std::to_string(i), pRanges }, values);
    };

    std::vector<GeneRange> connectionRanges = { indexRange("neuron1", neuronCount + pInputNeurons.size()), indexRange("neuron2", neuronCount) };
    connectionRanges.insert(connectionRanges.end(), sConnectionRanges.begin(), sConnectionRanges.end());

    // type: 0 for length, 1 for direction, or for the angles of an angled spring
    const auto actuatorRanges = [&](float pMinType, const std::vector<GeneRange>& pLengthRanges, const std::vector<GeneRange>& pAngleRanges)
    {
        std::vector<GeneRange> ranges = { { "type", pMinType, 1.0f, sProbability, 1.0f, true }, indexRange("neuron", neuronCount), indexRange("spring", springCount) };
        const std::vector<GeneRange> dirRanges = directionRanges(pCreature.isFlat());
        ranges.insert(ranges.end(), dirRanges.begin(), dirRanges.end());
        ranges.insert(ranges.end(), pLengthRanges.begin(), pLengthRanges.end());
        if (hasAngleSprings) ranges.insert(ranges.end(), pAngleRanges.begin(), pAngleRanges.end());
        return ranges;
    };

    add(genotype.neurons(), "neuron", neuronCount, sNeuronRanges);
    add(genotype.connections(), "connection", size(pSize.mConnections, springCount, 4), connectionRanges);
    add(genotype.sensors(), "sensor", size(pSize.mSensors, springCount, 1), actuatorRanges(0.0f, sLengthSensorRanges, angleSensorRanges(pCreature.isFlat())));
    add(genotype.motors(), "motor", size(pSize.mMotors, springCount, 1), actuatorRanges(1.0f, sLengthMotorRanges, angleMotorRanges(pCreature.isFlat()))); // only direction or angle motors, unless the range is changed

    genotype.randomize(pRandom);

    return genotype;
}

void
Genotype::setMutationProbability(float pMutationProbability)
{
    for (Chromosome& chromosome : mChromosomes) chromosome.setMutationProbability(pMutationProbability);
}

void
Genotype::randomize(RandomGenerator& pRandom)
{
    for (Chromosome& chromosome : mChromosomes)
    {
        if (mKind == Kind::NewNetwork || &chromosome != &motors()) chromosome.randomize(pRandom);
    }
}

void
Genotype::mutate(RandomGenerator& pRandom)
{
    for (Chromosome& chromosome : mChromosomes) chromosome.mutate(pRandom);
}

void
Genotype::recombine(const Genotype& pGenotype, float pProbability, RandomGenerator& pRandom)
{
    for (size_t cI = 0; cI < mChromosomes.size(); ++cI)
    {
        if (pRandom.chance(pProbability)) mChromosomes[cI].recombine(pGenotype.mChromosomes[cI], pRandom);
    }
}
