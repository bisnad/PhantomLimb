/** \file dab_pl_evo_skeleton_fitness.cpp
*/

#include "dab_pl_evo_skeleton_fitness.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_skeleton.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

void
requireSkeleton(int pSkeletonId)
{
    if (BodySimulation::get().skeleton(pSkeletonId) == nullptr) throw EvolutionException("there is no skeleton " + std::to_string(pSkeletonId));
}

/// How well directions agree with their average. 1: all are parallel
float
alignment(const std::vector<Vectorf<3>>& pDirections)
{
    Vectorf<3> average = Vectorf<3>::Zero();
    for (const Vectorf<3>& direction : pDirections) average += direction;
    average.normalize();

    float sum = 0.0f;
    for (const Vectorf<3>& direction : pDirections) sum += std::pow(average.dot(direction), 2.0f);

    return std::sqrt(sum / pDirections.size());
}

} // namespace

void
SkeletonSensorFitness::check() const
{
    requireSkeleton(mSkeletonId);
}

float
SkeletonSensorFitness::measure(const Creature& pCreature) const
{
    const std::vector<SensorNeuron*> creatureSensors = pCreature.sensors();
    const std::vector<SensorNeuron*> skeletonSensors = BodySimulation::get().sensorNeurons("^Skeleton" + std::to_string(mSkeletonId) + "_");

    float similarity = 0.0f;
    size_t count = 0;
    for (const SensorNeuron* sensor : creatureSensors)
    {
        if (count == skeletonSensors.size()) break;
        if (dynamic_cast<const DirSensor*>(sensor) == nullptr) continue;

        similarity += 1.0f - std::min(std::abs(sensor->activity() - skeletonSensors[count]->activity()), 1.0f);
        ++count;
    }

    return count > 0 ? similarity / count : 0.0f;
}

void
SkeletonSpreadFitness::check() const
{
    requireSkeleton(mSkeletonId);
}

float
SkeletonSpreadFitness::measure(const Creature& pCreature) const
{
    const Skeleton* skeleton = BodySimulation::get().skeleton(mSkeletonId);
    if (skeleton == nullptr) return -1.0f;

    static const SkeletonJoint bones[][2] = {
        { SkeletonJoint::LeftShoulder, SkeletonJoint::LeftElbow }, { SkeletonJoint::RightShoulder, SkeletonJoint::RightElbow },
        { SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand }, { SkeletonJoint::RightElbow, SkeletonJoint::RightHand },
        { SkeletonJoint::LeftHip, SkeletonJoint::LeftKnee }, { SkeletonJoint::RightHip, SkeletonJoint::RightKnee },
        { SkeletonJoint::LeftKnee, SkeletonJoint::LeftFoot }, { SkeletonJoint::RightKnee, SkeletonJoint::RightFoot } };

    std::vector<Vectorf<3>> skeletonDirections, creatureDirections;
    for (const auto& bone : bones) skeletonDirections.push_back((skeleton->jointPosition(bone[1]) - skeleton->jointPosition(bone[0])).normalized());
    for (const DirSpring* spring : pCreature.springs()) creatureDirections.push_back(spring->direction());

    return -std::abs(alignment(creatureDirections) - alignment(skeletonDirections));
}
