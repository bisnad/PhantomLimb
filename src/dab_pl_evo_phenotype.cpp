/** \file dab_pl_evo_phenotype.cpp
*/

#include "dab_pl_evo_phenotype.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_genotype.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

Vectorf<3>
direction(const Chromosome& pChromosome, size_t pGeneIndex, const std::string& pName)
{
    return Vectorf<3>(pChromosome.value(pGeneIndex, pName + "X"), pChromosome.value(pGeneIndex, pName + "Y"), pChromosome.value(pGeneIndex, pName + "Z"));
}

Vectorf<3>
angles(const Chromosome& pChromosome, size_t pGeneIndex, const std::string& pName)
{
    return Vectorf<3>(pChromosome.value(pGeneIndex, pName + "Angle1"), pChromosome.value(pGeneIndex, pName + "Angle2"), pChromosome.value(pGeneIndex, pName + "Twist"));
}

/// For sensors and motors. pAngles: what the angles of the genes are relative to.
template<typename DirType, typename AngleType, typename LengthType, typename Type>
void
setLimits(Type* pObject, const Chromosome& pChromosome, size_t pGeneIndex, float pRestLength, const Vectorf<3>& pAngles)
{
    if (DirType* dirObject = dynamic_cast<DirType*>(pObject))
    {
        dirObject->setMinDirection(direction(pChromosome, pGeneIndex, "min"));
        dirObject->setMaxDirection(direction(pChromosome, pGeneIndex, "max"));
    }
    else if (AngleType* angleObject = dynamic_cast<AngleType*>(pObject))
    {
        angleObject->setMinAngles(pAngles + angles(pChromosome, pGeneIndex, "min"));
        angleObject->setMaxAngles(pAngles + angles(pChromosome, pGeneIndex, "max"));
    }
    else if (LengthType* lengthObject = dynamic_cast<LengthType*>(pObject))
    {
        lengthObject->setMinLength(pChromosome.value(pGeneIndex, "minLength") * pRestLength);
        lengthObject->setMaxLength(pChromosome.value(pGeneIndex, "maxLength") * pRestLength);
    }
}

void
setValues(Neuron* pNeuron, const Chromosome& pChromosome, size_t pGeneIndex)
{
    const float limit1 = pChromosome.value(pGeneIndex, "minActivity");
    const float limit2 = pChromosome.value(pGeneIndex, "maxActivity");

    pNeuron->setMinActivity(std::min(limit1, limit2));
    pNeuron->setMaxActivity(std::max(limit1, limit2));
    pNeuron->setGain(pChromosome.value(pGeneIndex, "gain"));
    pNeuron->setDecay(pChromosome.value(pGeneIndex, "decay"));
    pNeuron->setFireThreshold(pChromosome.value(pGeneIndex, "fireThreshold"));
    pNeuron->setFireDecay(pChromosome.value(pGeneIndex, "fireDecay"));
    pNeuron->setRefractoryPeriod(static_cast<int>(pChromosome.value(pGeneIndex, "refractoryPeriod")));

    pNeuron->setActivity(pChromosome.value(pGeneIndex, "activity"));
    pNeuron->refresh();
    pNeuron->resetCurrentRefractoryPeriod();
}

/// Finds the object of each gene by its name.
template<typename Type, typename Find>
std::vector<Type*>
findObjects(const Chromosome& pChromosome, const std::string& pKind, Find pFind)
{
    std::vector<Type*> objects;
    for (size_t gI = 0; gI < pChromosome.geneCount(); ++gI)
    {
        objects.push_back(pFind(pChromosome.gene(gI).mName));
        if (objects.back() == nullptr) throw EvolutionException("there is no " + pKind + " " + pChromosome.gene(gI).mName);
    }

    return objects;
}

} // namespace

Phenotype::Phenotype(const Creature& pCreature, const std::vector<MotorExclusion>& pMotorExclusions)
: mCreature(pCreature)
, mMotorExclusions(pMotorExclusions)
{}

void
Phenotype::build(const Genotype& pGenotype) const
{
    if (pGenotype.kind() == Genotype::Kind::ExistingNetwork) changeNetwork(pGenotype);
    else createNetwork(pGenotype);
}

void
Phenotype::changeNetwork(const Genotype& pGenotype) const
{
    BodySimulation& body = BodySimulation::get();
    NeuralSimulation& neural = NeuralSimulation::get();

    const Chromosome& neuronGenes = pGenotype.neurons();
    const Chromosome& connectionGenes = pGenotype.connections();
    const Chromosome& sensorGenes = pGenotype.sensors();
    const Chromosome& motorGenes = pGenotype.motors();

    const auto neurons = findObjects<Neuron>(neuronGenes, "neuron", [&](const std::string& pName) { return neural.neuron(pName); });
    const auto connections = findObjects<NeuralConnection>(connectionGenes, "connection", [&](const std::string& pName) { return neural.connection(pName); });
    const auto sensors = findObjects<SensorNeuron>(sensorGenes, "sensor", [&](const std::string& pName) { return body.sensorNeuron(pName); });
    const auto motors = findObjects<MotorNeuron>(motorGenes, "motor", [&](const std::string& pName) { return body.motorNeuron(pName); });

    std::vector<float> sensorLengths, motorLengths;
    std::vector<Vectorf<3>> motorAngles;
    for (const SensorNeuron* sensor : sensors) sensorLengths.push_back(mCreature.restLength(sensor->spring()));
    for (const MotorNeuron* motor : motors) motorLengths.push_back(mCreature.restLength(motor->spring()));
    for (const MotorNeuron* motor : motors) motorAngles.push_back(mCreature.restAngles(motor->spring()));

    for (size_t gI = 0; gI < neurons.size(); ++gI) setValues(neurons[gI], neuronGenes, gI);

    for (size_t gI = 0; gI < connections.size(); ++gI)
    {
        connections[gI]->setScale(connectionGenes.value(gI, "scale"));
        connections[gI]->setDelay(static_cast<int>(connectionGenes.value(gI, "delay")));
        connections[gI]->clearQueue();
    }

    for (size_t gI = 0; gI < sensors.size(); ++gI)
    {
        if (TouchSensor* touchSensor = dynamic_cast<TouchSensor*>(sensors[gI]))
        {
            touchSensor->setMinTouch(sensorGenes.value(gI, "minTouch"));
            touchSensor->setMaxTouch(sensorGenes.value(gI, "maxTouch"));
        }
        else setLimits<DirSensor, AngleSensor, LengthSensor>(sensors[gI], sensorGenes, gI, sensorLengths[gI], Vectorf<3>::Zero());
    }
    for (size_t gI = 0; gI < motors.size(); ++gI) setLimits<DirMotor, AngleMotor, LengthMotor>(motors[gI], motorGenes, gI, motorLengths[gI], motorAngles[gI]);
}

void
Phenotype::createNetwork(const Genotype& pGenotype) const
{
    // the place of each spring
    std::vector<std::pair<std::string, int>> springs;
    for (const BodySegment* segment : mCreature.segments())
    {
        for (size_t sI = 0; sI < segment->springs().size(); ++sI) springs.push_back({ segment->name(), static_cast<int>(sI) });
    }

    const Chromosome& neuronGenes = pGenotype.neurons();
    const Chromosome& connectionGenes = pGenotype.connections();

    // the previous network, and those of its neurons that were not connected to anything
    mCreature.removeNetwork();
    for (size_t gI = 0; gI < neuronGenes.geneCount(); ++gI) delete NeuralSimulation::get().neuron(neuronGenes.gene(gI).mName);

    std::vector<Neuron*> neurons;
    for (size_t gI = 0; gI < neuronGenes.geneCount(); ++gI)
    {
        neurons.push_back(new Neuron(neuronGenes.gene(gI).mName, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0));
        setValues(neurons.back(), neuronGenes, gI);
    }

    // neurons of skeletons don't always exist
    std::vector<Neuron*> sources = neurons;
    for (const std::string& name : pGenotype.inputNeurons()) sources.push_back(NeuralSimulation::get().neuron(name));

    const auto find = [](const auto& pObjects, float pIndex) { return pIndex >= 0.0f && pIndex < pObjects.size() ? static_cast<int>(pIndex) : -1; };

    for (size_t gI = 0; gI < connectionGenes.geneCount(); ++gI)
    {
        const int index1 = find(sources, connectionGenes.value(gI, "neuron1"));
        const int index2 = find(neurons, connectionGenes.value(gI, "neuron2"));
        if (index1 < 0 || index2 < 0 || sources[index1] == nullptr) continue;

        sources[index1]->connect(neurons[index2], connectionGenes.value(gI, "scale"), static_cast<int>(connectionGenes.value(gI, "delay")));
    }

    const auto isAngled = [](const std::pair<std::string, int>& pSpring) { return BodySimulation::get().bodySegment(pSpring.first)->spring(pSpring.second)->type() == SpringType::Angled; };

    const auto forEachExpressed = [&](const Chromosome& pChromosome, const auto& pFunction)
    {
        for (size_t gI = 0; gI < pChromosome.geneCount(); ++gI)
        {
            const int neuronIndex = find(neurons, pChromosome.value(gI, "neuron"));
            const int springIndex = find(springs, pChromosome.value(gI, "spring"));
            if (neuronIndex >= 0 && springIndex >= 0) pFunction(gI, pChromosome.gene(gI).mName, neurons[neuronIndex]->name(), springs[springIndex], pChromosome.value(gI, "type") == 0.0f);
        }
    };

    forEachExpressed(pGenotype.sensors(), [&](size_t pGeneIndex, const std::string& pName, const std::string& pNeuron, const std::pair<std::string, int>& pSpring, bool pLength)
    {
        SensorNeuron* sensor;
        if (pLength) sensor = new LengthSensor(pName, pNeuron, pSpring.first, pSpring.second);
        else if (isAngled(pSpring)) sensor = new AngleSensor(pName, pNeuron, pSpring.first, pSpring.second);
        else sensor = new DirSensor(pName, pNeuron, pSpring.first, pSpring.second);

        setLimits<DirSensor, AngleSensor, LengthSensor>(sensor, pGenotype.sensors(), pGeneIndex, mCreature.restLength(sensor->spring()), Vectorf<3>::Zero());
    });

    forEachExpressed(pGenotype.motors(), [&](size_t pGeneIndex, const std::string& pName, const std::string& pNeuron, const std::pair<std::string, int>& pSpring, bool pLength)
    {
        if (isExcluded(pSpring.first, pSpring.second)) return;

        MotorNeuron* motor;
        if (pLength) motor = new LengthMotor(pName, pNeuron, pSpring.first, pSpring.second);
        else if (isAngled(pSpring)) motor = new AngleMotor(pName, pNeuron, pSpring.first, pSpring.second);
        else motor = new DirMotor(pName, pNeuron, pSpring.first, pSpring.second);

        setLimits<DirMotor, AngleMotor, LengthMotor>(motor, pGenotype.motors(), pGeneIndex, mCreature.restLength(motor->spring()), mCreature.restAngles(motor->spring()));
    });
}

bool
Phenotype::isExcluded(const std::string& pSegmentName, int pSpringIndex) const
{
    return std::any_of(mMotorExclusions.begin(), mMotorExclusions.end(), [&](const MotorExclusion& pExclusion)
    {
        if (!pExclusion.mSegmentName.empty() && pExclusion.mSegmentName != pSegmentName) return false;
        return pExclusion.mFirstSpring < 0 || (pSpringIndex >= pExclusion.mFirstSpring && pSpringIndex <= std::max(pExclusion.mFirstSpring, pExclusion.mLastSpring));
    });
}
