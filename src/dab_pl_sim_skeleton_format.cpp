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

struct StandardJoint
{
    const char* mName;
    int mParent;
    const char* mBoneName;
    std::array<float, 4> mSensorRange;
    float mStartPosition[3];
};

/// The same as configs/skeleton/Kinect_config.json, so that old files can be read without it.
///
/// The ranges were measured with real people. In the original software, TorsoNeck ended at the head, and the
/// HipKnee bones started at the hands. Bones whose direction was measured relative to one of these
/// bones, or to none because of them, have a sensor for all directions instead.
const StandardJoint sJoints[] = {
    { "Torso", -1, "", { { 0.0f, 0.0f, 0.0f, 0.0f } }, { 0.5f, 0.6f, 0.0f } },
    { "Head", 6, "NeckHead", { { 0.0f, -1.0f, 2.0f, 1.0f } }, { 0.5f, 0.9f, 0.0f } },
    { "LeftShoulder", 0, "TorsoLeftShoulder", { { 0.000669003f, -0.606399f, 1.0f, 0.990888f } }, { 0.4f, 0.7f, 0.0f } },
    { "RightShoulder", 0, "TorsoRightShoulder", { { 0.322469f, 0.0f, 1.90028f, 0.999455f } }, { 0.6f, 0.7f, 0.0f } },
    { "LeftElbow", 2, "LeftShoulderElbow", { { 0.000773847f, -0.9998f, 1.92172f, 0.133516f } }, { 0.2f, 0.7f, 0.0f } },
    { "RightElbow", 3, "RightShoulderElbow", { { 0.000258863f, -0.686533f, 1.99998f, 0.999656f } }, { 0.8f, 0.7f, 0.0f } },
    { "Neck", 0, "TorsoNeck", { { 0.601006f, 0.0f, 1.40909f, 0.999621f } }, { 0.5f, 0.7f, 0.0f } },
    { "LeftHand", 4, "LeftElbowHand", { { 0.0f, -0.999715f, 1.93525f, 0.99546f } }, { 0.0f, 0.7f, 0.0f } },
    { "RightHand", 5, "RightElbowHand", { { 0.000002563f, -0.997289f, 1.98412f, 0.999795f } }, { 1.0f, 0.7f, 0.0f } },
    { "LeftHip", 0, "TorsoLeftHip", { { 0.240651f, -0.986786f, 1.84509f, 0.0f } }, { 0.4f, 0.5f, 0.0f } },
    { "RightHip", 0, "TorsoRightHip", { { 0.957477f, -0.999489f, 1.99944f, 0.395625f } }, { 0.6f, 0.5f, 0.0f } },
    { "LeftKnee", 9, "LeftHipKnee", { { 0.0f, -1.0f, 2.0f, 1.0f } }, { 0.4f, 0.25f, 0.0f } },
    { "RightKnee", 10, "RightHipKnee", { { 0.0f, -1.0f, 2.0f, 1.0f } }, { 0.6f, 0.25f, 0.0f } },
    { "LeftFoot", 11, "LeftKneeFoot", { { 0.0f, -1.0f, 2.0f, 1.0f } }, { 0.4f, 0.0f, 0.0f } },
    { "RightFoot", 12, "RightKneeFoot", { { 0.0f, -1.0f, 2.0f, 1.0f } }, { 0.6f, 0.0f, 0.0f } } };

const int sMaxJointCount = 1000; ///< so that a faulty file can't create millions of them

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
        std::vector<std::string> names;
        std::vector<int> parents;
        Details details;
        for (const StandardJoint& joint : sJoints)
        {
            names.push_back(joint.mName);
            parents.push_back(joint.mParent);
            details.mBoneNames.push_back(joint.mBoneName);
            details.mSensorRanges.push_back(joint.mSensorRange);
            details.mStartPositions.push_back({ { joint.mStartPosition[0], joint.mStartPosition[1], joint.mStartPosition[2] } });
        }
        details.mLimbs = { 4, 5, 7, 8, 11, 12, 13, 14 };
        details.mAdditionalLines = { { { 2, 3 } }, { { 9, 10 } } };
        return std::make_shared<const SkeletonFormat>("Kinect", names, parents, details);
    }();

    return format;
}

SkeletonFormat::SkeletonFormat(const std::string& pName, const std::vector<std::string>& pJointNames, const std::vector<int>& pParents, const Details& pDetails)
: mName(pName)
, mJointNames(pJointNames)
, mParents(pParents)
, mDetails(pDetails)
{
    const int count = jointCount();
    if (count < 2) fail("at least two joints are necessary");
    if (count > sMaxJointCount) fail("there are too many joints");
    if (static_cast<int>(mParents.size()) != count) fail("jointParents must have as many elements as jointNames");

    // each list is either missing or complete
    const auto checkSize = [count](size_t pSize, const std::string& pKey) { if (pSize != 0 && pSize != static_cast<size_t>(count)) fail(pKey + " must have as many elements as jointNames"); };
    checkSize(mDetails.mBoneNames.size(), "boneNames");
    checkSize(mDetails.mSensorRanges.size(), "sensorRanges");
    checkSize(mDetails.mStartPositions.size(), "startPositions");
    const auto checkJoint = [count](int pJoint, const std::string& pKey) { if (pJoint < 0 || pJoint >= count) fail(pKey + " contains the joint " + std::to_string(pJoint) + ", which doesn't exist"); };
    for (int joint : mDetails.mLimbs) checkJoint(joint, "limbs");
    for (const Line& line : mDetails.mAdditionalLines)
    {
        for (int joint : line) checkJoint(joint, "additionalLines");
    }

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

    // The sensors measure the difference to the direction of the previous bone (1, 0, 0). As in the original
    // software, they ignore the z direction.
    std::set<std::string> boneNames;
    std::vector<int> depths(count, 0);
    for (size_t oI = 1; oI < order.size(); ++oI)
    {
        const int joint = order[oI];
        const int parent = mParents[joint];
        depths[joint] = depths[parent] + 1;
        const std::string& boneName = mDetails.mBoneNames.empty() ? mJointNames[joint] : mDetails.mBoneNames[joint];
        if (boneName.empty()) fail("the bone of " + mJointNames[joint] + " has no name");
        if (!boneNames.insert(boneName).second) fail("there are several bones with the name " + boneName);

        const std::array<float, 4> range = mDetails.mSensorRanges.empty() ? std::array<float, 4>{ { 0.0f, -1.0f, 2.0f, 1.0f } } : mDetails.mSensorRanges[joint];
        mBones.push_back({ boneName, parent, joint, joint, Vectorf<3>(range[0], range[1], 0.0f), Vectorf<3>(range[2], range[3], 0.0f) });
        mLines.push_back({ { parent, joint } });
    }
    mLimbs = mLines;
    if (!mDetails.mLimbs.empty())
    {
        mLimbs.clear();
        for (int joint : mDetails.mLimbs)
        {
            if (joint == root) fail("limbs contains " + mJointNames[root] + ", which has no parent");
            mLimbs.push_back({ { mParents[joint], joint } });
        }
    }
    mLines.insert(mLines.end(), mDetails.mAdditionalLines.begin(), mDetails.mAdditionalLines.end());

    for (int jI = 0; jI < count; ++jI)
    {
        if (mDetails.mStartPositions.empty()) mStartPositions.push_back(Vectorf<3>(static_cast<float>(jI) / (count - 1), 1.0f - 0.1f * depths[jI], 0.0f));
        else mStartPositions.push_back(Vectorf<3>(mDetails.mStartPositions[jI].data()));
    }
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
    Details details;
    if (reader.has("boneNames")) details.mBoneNames = reader.list<std::string>("boneNames");
    if (reader.has("sensorRanges")) details.mSensorRanges = reader.list<std::array<float, 4>>("sensorRanges");
    if (reader.has("limbs")) details.mLimbs = reader.list<int>("limbs");
    if (reader.has("additionalLines")) details.mAdditionalLines = reader.list<Line>("additionalLines");
    if (reader.has("startPositions")) details.mStartPositions = reader.list<std::array<float, 3>>("startPositions");
    if (!reader.has("jointChildren")) return std::make_shared<SkeletonFormat>(name, jointNames, reader.list<int>("jointParents"), details);

    const std::vector<int> parents = findParents(reader.get<std::vector<std::vector<int>>>("jointChildren"), jointNames);
    const std::shared_ptr<SkeletonFormat> format = std::make_shared<SkeletonFormat>(name, jointNames, parents, details);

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
    json data = { { "name", mName }, { "jointNames", mJointNames }, { "jointParents", mParents } };
    if (!mDetails.mBoneNames.empty()) data["boneNames"] = mDetails.mBoneNames;
    if (!mDetails.mSensorRanges.empty()) data["sensorRanges"] = mDetails.mSensorRanges;
    if (!mDetails.mLimbs.empty()) data["limbs"] = mDetails.mLimbs;
    if (!mDetails.mAdditionalLines.empty()) data["additionalLines"] = mDetails.mAdditionalLines;
    if (!mDetails.mStartPositions.empty()) data["startPositions"] = mDetails.mStartPositions;

    return JsonWriter::toText(data);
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
    return this == &pFormat || (mJointNames == pFormat.mJointNames && mParents == pFormat.mParents && mDetails == pFormat.mDetails);
}
