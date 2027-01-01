/** \file dab_pl_sim_skeleton_format.cpp
*/

#include "dab_pl_sim_skeleton_format.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_json_writer.h"
#include "dab_pl_serialize_tools.h"

#include <algorithm>
#include <set>

using namespace dab;
using namespace dab::pl;
using nlohmann::json;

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

struct StandardBone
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
const StandardBone sBones[] = {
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

/// The lines of the original software. They are not the same as the bones.
const SkeletonJoint sLines[][2] = {
    { SkeletonJoint::Neck, SkeletonJoint::Head },
    { SkeletonJoint::Torso, SkeletonJoint::LeftShoulder },
    { SkeletonJoint::LeftShoulder, SkeletonJoint::LeftElbow },
    { SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand },
    { SkeletonJoint::Torso, SkeletonJoint::RightShoulder },
    { SkeletonJoint::RightShoulder, SkeletonJoint::RightElbow },
    { SkeletonJoint::RightElbow, SkeletonJoint::RightHand },
    { SkeletonJoint::Torso, SkeletonJoint::LeftHip },
    { SkeletonJoint::LeftHip, SkeletonJoint::LeftKnee },
    { SkeletonJoint::LeftKnee, SkeletonJoint::LeftFoot },
    { SkeletonJoint::Torso, SkeletonJoint::RightHip },
    { SkeletonJoint::RightHip, SkeletonJoint::RightKnee },
    { SkeletonJoint::RightKnee, SkeletonJoint::RightFoot },
    { SkeletonJoint::LeftShoulder, SkeletonJoint::RightShoulder },
    { SkeletonJoint::LeftHip, SkeletonJoint::RightHip } };

const SkeletonJoint sLimbs[][2] = {
    { SkeletonJoint::LeftShoulder, SkeletonJoint::LeftElbow }, { SkeletonJoint::RightShoulder, SkeletonJoint::RightElbow },
    { SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand }, { SkeletonJoint::RightElbow, SkeletonJoint::RightHand },
    { SkeletonJoint::LeftHip, SkeletonJoint::LeftKnee }, { SkeletonJoint::RightHip, SkeletonJoint::RightKnee },
    { SkeletonJoint::LeftKnee, SkeletonJoint::LeftFoot }, { SkeletonJoint::RightKnee, SkeletonJoint::RightFoot } };

const int sMaxJointCount = 1000; ///< so that a faulty file can't create millions of them

SkeletonFormat::Line
line(const SkeletonJoint (&pJoints)[2])
{
    return { { static_cast<int>(pJoints[0]), static_cast<int>(pJoints[1]) } };
}

[[noreturn]] void
fail(const std::string& pProblem)
{
    throw SerializeException("the skeleton format is not valid: " + pProblem);
}

/// Each joint can only be the child of one other joint.
std::vector<int>
findParents(const std::vector<std::vector<int>>& pChildren, const std::vector<std::string>& pJointNames)
{
    const int jointCount = static_cast<int>(pJointNames.size());
    if (static_cast<int>(pChildren.size()) != jointCount) fail("jointChildren must have as many elements as jointNames");

    std::vector<int> parents(jointCount, -1);
    for (int jI = 0; jI < jointCount; ++jI)
    {
        for (int child : pChildren[jI])
        {
            if (child < 0 || child >= jointCount) fail(pJointNames[jI] + " has the child " + std::to_string(child) + ", which doesn't exist");
            if (parents[child] >= 0) fail(pJointNames[child] + " is the child of several joints");
            parents[child] = jI;
        }
    }

    return parents;
}

} // namespace

const std::shared_ptr<const SkeletonFormat>&
SkeletonFormat::standard()
{
    static const std::shared_ptr<const SkeletonFormat> format = []
    {
        std::shared_ptr<SkeletonFormat> result(new SkeletonFormat());
        result->mName = "standard";
        result->mJointNames.assign(std::begin(sJointNames), std::end(sJointNames));
        for (const auto& position : sStartPositions) result->mStartPositions.push_back(Vectorf<3>(position[0], position[1], position[2]));
        for (const StandardBone& bone : sBones)
        {
            result->mBones.push_back({ bone.mName, static_cast<int>(bone.mJoint1), static_cast<int>(bone.mJoint2), static_cast<int>(bone.mNeuron),
                Vectorf<3>(bone.mMinDirection[0], bone.mMinDirection[1], 0.0f), Vectorf<3>(bone.mMaxDirection[0], bone.mMaxDirection[1], 0.0f) });
        }
        for (const auto& joints : sLines) result->mLines.push_back(line(joints));
        for (const auto& joints : sLimbs) result->mLimbs.push_back(line(joints));
        return result;
    }();

    return format;
}

SkeletonFormat::SkeletonFormat(const std::string& pName, const std::vector<std::string>& pJointNames, const std::vector<int>& pParents)
: mName(pName)
, mJointNames(pJointNames)
, mParents(pParents)
{
    const int count = jointCount();
    if (count < 2) fail("at least two joints are necessary");
    if (count > sMaxJointCount) fail("there are too many joints");
    if (static_cast<int>(mParents.size()) != count) fail("jointParents must have as many elements as jointNames");

    std::set<std::string> names;
    for (const std::string& name : mJointNames)
    {
        if (name.empty()) fail("a joint has no name");
        if (!names.insert(name).second) fail("there are several joints with the name " + name);
    }

    int root = -1;
    for (int jI = 0; jI < count; ++jI)
    {
        if (mParents[jI] < -1 || mParents[jI] >= count) fail(mJointNames[jI] + " has the parent " + std::to_string(mParents[jI]) + ", which doesn't exist");
        if (mParents[jI] >= 0) continue;
        if (root >= 0) fail(mJointNames[root] + " and " + mJointNames[jI] + " both have no parent");
        root = jI;
    }
    if (root < 0) fail("there is no joint without a parent");

    // from the root outwards. Joints in a circle are never reached.
    std::vector<int> order = { root };
    for (size_t oI = 0; oI < order.size(); ++oI)
    {
        for (int jI = 0; jI < count; ++jI)
        {
            if (mParents[jI] == order[oI]) order.push_back(jI);
        }
    }
    if (static_cast<int>(order.size()) != count) fail("some joints are not connected to " + mJointNames[root]);

    // The sensors measure the difference to the direction of the previous bone (1, 0, 0). As in the standard
    // format, they ignore the z direction.
    std::vector<int> depths(count, 0);
    for (size_t oI = 1; oI < order.size(); ++oI)
    {
        const int joint = order[oI];
        const int parent = mParents[joint];
        depths[joint] = depths[parent] + 1;
        mBones.push_back({ mJointNames[joint], parent, joint, joint, Vectorf<3>(0.0f, -1.0f, 0.0f), Vectorf<3>(2.0f, 1.0f, 0.0f) });
        mLines.push_back({ { parent, joint } });
    }
    mLimbs = mLines;

    for (int jI = 0; jI < count; ++jI) mStartPositions.push_back(Vectorf<3>(static_cast<float>(jI) / (count - 1), 1.0f - 0.1f * depths[jI], 0.0f));
}

std::shared_ptr<const SkeletonFormat>
SkeletonFormat::load(const std::string& pFileName)
{
    std::string name = pFileName.substr(pFileName.find_last_of("/\\:") + 1); // also works if nothing is found
    for (const std::string& ending : { std::string(".json"), std::string("_config") })
    {
        if (name.size() > ending.size() && name.compare(name.size() - ending.size(), ending.size(), ending) == 0) name.resize(name.size() - ending.size());
    }

    return parse(SerializeTools::load(pFileName), name);
}

std::shared_ptr<const SkeletonFormat>
SkeletonFormat::parse(const std::string& pText, const std::string& pName)
{
    const json data = JsonReader::parse(pText);
    const JsonReader reader(data, "");

    const std::string name = reader.get<std::string>("name", pName);
    const std::vector<std::string> jointNames = reader.list<std::string>("jointNames");
    if (!reader.has("jointChildren")) return std::make_shared<SkeletonFormat>(name, jointNames, reader.list<int>("jointParents"));

    const std::vector<int> parents = findParents(reader.get<std::vector<std::vector<int>>>("jointChildren"), jointNames);
    const std::shared_ptr<SkeletonFormat> format = std::make_shared<SkeletonFormat>(name, jointNames, parents);

    if (reader.has("jointParents"))
    {
        const std::vector<int> otherParents = reader.list<int>("jointParents");
        if (otherParents.size() != parents.size()) fail("jointParents must have as many elements as jointNames");

        for (size_t jI = 0; jI < parents.size(); ++jI)
        {
            if (parents[jI] == otherParents[jI]) continue;
            format->mWarnings.push_back("the parent of " + jointNames[jI] + " is " + std::to_string(parents[jI]) + " in jointChildren, but " + std::to_string(otherParents[jI]) + " in jointParents");
        }
    }

    return format;
}

std::string
SkeletonFormat::serialize() const
{
    return JsonWriter::toText({ { "name", mName }, { "jointNames", mJointNames }, { "jointParents", mParents } });
}

int
SkeletonFormat::findJoint(const std::string& pName) const
{
    const auto joint = std::find(mJointNames.begin(), mJointNames.end(), pName);
    return joint != mJointNames.end() ? static_cast<int>(joint - mJointNames.begin()) : -1;
}

bool
SkeletonFormat::operator==(const SkeletonFormat& pFormat) const
{
    return this == &pFormat || (mJointNames == pFormat.mJointNames && mParents == pFormat.mParents);
}
