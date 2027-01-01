/** \file dab_pl_sim_skeleton.cpp
*/

#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

std::string
prefix(int pSkeletonId)
{
    return "Skeleton" + std::to_string(pSkeletonId) + "_";
}

std::string
sensorName(int pSkeletonId, const SkeletonFormat::Bone& pBone)
{
    return prefix(pSkeletonId) + pBone.mName + "DirSensor";
}

} // namespace

Skeleton::Skeleton(int pId, const std::shared_ptr<const SkeletonFormat>& pFormat)
: mId(pId)
, mFormat(pFormat)
, mActive(false)
{
    create();
}

Skeleton::~Skeleton()
{
    // This also deletes the sensors. Neurons can be deleted already, so they are searched for.
    for (int jI = 0; jI < mFormat->jointCount(); ++jI) delete NeuralSimulation::get().neuron(neuronName(mId, mFormat->jointName(jI)));
}

void
Skeleton::create()
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();
    mPositions = mFormat->startPositions();

    for (int jI = 0; jI < mFormat->jointCount(); ++jI)
    {
        mJoints.push_back(new MassPoint(1.0f, mPositions[jI]));

        // the sensors set the activity, so it doesn't change on its own
        const std::string name = neuronName(mId, mFormat->jointName(jI));
        if (neuralSimulation.neuron(name) == nullptr) new Neuron(name, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    }

    for (const SkeletonFormat::Bone& bone : mFormat->bones())
    {
        mBones.emplace_back(new DirSpring(mJoints[bone.mJoint1], mJoints[bone.mJoint2]));

        // registers itself with the BodySimulation
        DirSensor* sensor = new DirSensor(sensorName(mId, bone), neuralSimulation.neuron(neuronName(mId, mFormat->jointName(bone.mNeuronJoint))), mBones.back().get());
        sensor->setMinDirection(bone.mMinDirection);
        sensor->setMaxDirection(bone.mMaxDirection);
    }

    updateBones();
}

void
Skeleton::setFormat(const std::shared_ptr<const SkeletonFormat>& pFormat)
{
    if (*pFormat == *mFormat) return;

    for (const SkeletonFormat::Bone& bone : mFormat->bones()) delete BodySimulation::get().sensorNeuron(sensorName(mId, bone));
    for (int jI = 0; jI < mFormat->jointCount(); ++jI)
    {
        const std::string& joint = mFormat->jointName(jI);
        if (pFormat->findJoint(joint) < 0) delete NeuralSimulation::get().neuron(neuronName(mId, joint));
    }
    mBones.clear();
    mJoints.clear();

    mFormat = pFormat;
    mActive = false;
    create();
}

const std::string&
Skeleton::jointName(SkeletonJoint pJoint)
{
    return SkeletonFormat::standard()->jointName(static_cast<int>(pJoint));
}

std::string
Skeleton::neuronName(int pSkeletonId, SkeletonJoint pJoint)
{
    return neuronName(pSkeletonId, jointName(pJoint));
}

std::string
Skeleton::neuronName(int pSkeletonId, const std::string& pJointName)
{
    return prefix(pSkeletonId) + pJointName + "Neuron";
}

void
Skeleton::update(const SkeletonTrackData& pTrackData)
{
    if (pTrackData.mSkeletonId != mId) return;

    if (pTrackData.mValid)
    {
        if (static_cast<int>(pTrackData.mPositions.size()) != pTrackData.mFormat->jointCount()) return;
        for (const Vectorf<3>& position : pTrackData.mPositions)
        {
            if (!position.allFinite()) return;
        }

        setFormat(pTrackData.mFormat);
        mPositions = pTrackData.mPositions;
        for (size_t jI = 0; jI < mJoints.size(); ++jI) mJoints[jI]->setPosition(mPositions[jI]);
        updateBones();
    }

    mActive = pTrackData.mValid;
}

void
Skeleton::updateBones()
{
    // the second part needs the new directions of the other bones
    for (const std::unique_ptr<DirSpring>& bone : mBones) bone->updateDirection();
    for (const std::unique_ptr<DirSpring>& bone : mBones) bone->updateRestDirection();
}
