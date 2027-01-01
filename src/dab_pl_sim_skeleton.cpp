/** \file dab_pl_sim_skeleton.cpp
*/

#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_simulation.h"

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sJointNames[] = {
    "Torso", "Head", "LeftShoulder", "RightShoulder", "LeftElbow", "RightElbow", "Neck", "LeftHand", "RightHand",
    "LeftHip", "RightHip", "LeftKnee", "RightKnee", "LeftFoot", "RightFoot" };

/// Standing with stretched arms, until the first tracking data arrives.
const float sStartPositions[][3] = {
    { 0.5f, 0.6f, 0.0f }, { 0.5f, 0.9f, 0.0f }, { 0.4f, 0.7f, 0.0f }, { 0.6f, 0.7f, 0.0f }, { 0.2f, 0.7f, 0.0f },
    { 0.8f, 0.7f, 0.0f }, { 0.5f, 0.7f, 0.0f }, { 0.0f, 0.7f, 0.0f }, { 1.0f, 0.7f, 0.0f }, { 0.4f, 0.5f, 0.0f },
    { 0.6f, 0.5f, 0.0f }, { 0.4f, 0.25f, 0.0f }, { 0.6f, 0.25f, 0.0f }, { 0.4f, 0.0f, 0.0f }, { 0.6f, 0.0f, 0.0f } };

struct Bone
{
    const char* mName;
    SkeletonJoint mJoint1;
    SkeletonJoint mJoint2;
    SkeletonJoint mNeuron; ///< the neuron that is changed by the sensor
    float mMinDirection[2]; ///< measured with real people. The sensors ignore the z direction.
    float mMaxDirection[2];
};

/// A bone must come after the bone it is connected to.
///
/// In the original software, TorsoNeck ends at the head, and the HipKnee bones start at the hands. This
/// looks like a mistake, but the sensor ranges were measured and creatures were evolved with it.
const Bone sBones[] = {
    { "NeckHead", SkeletonJoint::Neck, SkeletonJoint::Head, SkeletonJoint::Head, { 0.30995f, 0.0f }, { 1.48123f, 0.999604f } },
    { "TorsoNeck", SkeletonJoint::Torso, SkeletonJoint::Head, SkeletonJoint::Neck, { 0.601006f, 0.0f }, { 1.40909f, 0.999621f } },
    { "TorsoLeftShoulder", SkeletonJoint::Torso, SkeletonJoint::LeftShoulder, SkeletonJoint::LeftShoulder, { 0.000669003f, -0.606399f }, { 1.0f, 0.990888f } },
    { "TorsoRightShoulder", SkeletonJoint::Torso, SkeletonJoint::RightShoulder, SkeletonJoint::RightShoulder, { 0.322469f, 0.0f }, { 1.90028f, 0.999455f } },
    { "LeftShoulderElbow", SkeletonJoint::LeftShoulder, SkeletonJoint::LeftElbow, SkeletonJoint::LeftElbow, { 0.000773847f, -0.9998f }, { 1.92172f, 0.133516f } },
    { "RightShoulderElbow", SkeletonJoint::RightShoulder, SkeletonJoint::RightElbow, SkeletonJoint::RightElbow, { 0.000258863f, -0.686533f }, { 1.99998f, 0.999656f } },
    { "LeftElbowHand", SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand, SkeletonJoint::LeftHand, { 0.0f, -0.999715f }, { 1.93525f, 0.99546f } },
    { "RightElbowHand", SkeletonJoint::RightElbow, SkeletonJoint::RightHand, SkeletonJoint::RightHand, { 2.563e-06f, -0.997289f }, { 1.98412f, 0.999795f } },
    { "TorsoLeftHip", SkeletonJoint::Torso, SkeletonJoint::LeftHip, SkeletonJoint::LeftHip, { 0.240651f, -0.986786f }, { 1.84509f, 0.0f } },
    { "TorsoRightHip", SkeletonJoint::Torso, SkeletonJoint::RightHip, SkeletonJoint::RightHip, { 0.957477f, -0.999489f }, { 1.99944f, 0.395625f } },
    { "LeftHipKnee", SkeletonJoint::LeftHand, SkeletonJoint::LeftKnee, SkeletonJoint::LeftKnee, { 8.17776e-05f, -0.995276f }, { 1.99995f, 0.999966f } },
    { "RightHipKnee", SkeletonJoint::RightHand, SkeletonJoint::RightKnee, SkeletonJoint::RightKnee, { 3.58224e-05f, -0.999856f }, { 1.99963f, 0.995785f } },
    { "LeftKneeFoot", SkeletonJoint::LeftKnee, SkeletonJoint::LeftFoot, SkeletonJoint::LeftFoot, { 3.52859e-05f, -0.996823f }, { 1.88022f, 0.999864f } },
    { "RightKneeFoot", SkeletonJoint::RightKnee, SkeletonJoint::RightFoot, SkeletonJoint::RightFoot, { 1.2517e-06f, -0.940778f }, { 1.38377f, 0.998252f } } };

std::string
prefix(int pSkeletonId)
{
    return "Skeleton" + std::to_string(pSkeletonId) + "_";
}

} // namespace

const int SkeletonTrackData::sJointCount;

Skeleton::Skeleton(int pId)
: mId(pId)
, mActive(false)
{
    NeuralSimulation& neuralSimulation = NeuralSimulation::get();

    for (size_t jI = 0; jI < mJoints.size(); ++jI)
    {
        mPositions[jI] = Vectorf<3>(sStartPositions[jI][0], sStartPositions[jI][1], sStartPositions[jI][2]);
        mJoints[jI] = new MassPoint(1.0f, mPositions[jI]);

        // the sensors set the activity, so it doesn't change on its own
        const std::string name = neuronName(mId, static_cast<SkeletonJoint>(jI));
        if (neuralSimulation.neuron(name) == nullptr) new Neuron(name, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    }

    for (const Bone& bone : sBones)
    {
        mBones.emplace_back(new DirSpring(mJoints[static_cast<int>(bone.mJoint1)], mJoints[static_cast<int>(bone.mJoint2)]));

        // registers itself with the BodySimulation
        DirSensor* sensor = new DirSensor(prefix(mId) + bone.mName + "DirSensor", neuralSimulation.neuron(neuronName(mId, bone.mNeuron)), mBones.back().get());
        sensor->setMinDirection(Vectorf<3>(bone.mMinDirection[0], bone.mMinDirection[1], 0.0f));
        sensor->setMaxDirection(Vectorf<3>(bone.mMaxDirection[0], bone.mMaxDirection[1], 0.0f));
    }

    updateBones();
}

Skeleton::~Skeleton()
{
    // This also deletes the sensors. Neurons can be deleted already, so they are searched for.
    for (size_t jI = 0; jI < mJoints.size(); ++jI) delete NeuralSimulation::get().neuron(neuronName(mId, static_cast<SkeletonJoint>(jI)));
}

const std::string&
Skeleton::jointName(SkeletonJoint pJoint)
{
    return sJointNames[static_cast<int>(pJoint)];
}

bool
Skeleton::findJoint(const std::string& pName, SkeletonJoint& pJoint)
{
    for (int jI = 0; jI < SkeletonTrackData::sJointCount; ++jI)
    {
        if (sJointNames[jI] != pName) continue;

        pJoint = static_cast<SkeletonJoint>(jI);
        return true;
    }

    return false;
}

std::string
Skeleton::neuronName(int pSkeletonId, SkeletonJoint pJoint)
{
    return prefix(pSkeletonId) + jointName(pJoint) + "Neuron";
}

void
Skeleton::update(const SkeletonTrackData& pTrackData)
{
    if (pTrackData.mSkeletonId != mId) return;

    if (pTrackData.mValid)
    {
        for (const Vectorf<3>& position : pTrackData.mPositions)
        {
            if (!position.allFinite()) return;
        }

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
