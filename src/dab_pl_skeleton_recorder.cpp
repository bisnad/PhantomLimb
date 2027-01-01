/** \file dab_pl_skeleton_recorder.cpp
*/

#include "dab_pl_skeleton_recorder.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_json_writer.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;
using nlohmann::json;

void
SkeletonRecorder::clear()
{
    mFrames.clear();
    mPosition = 0;
}

void
SkeletonRecorder::play()
{
    if (mFrames.empty()) return;
    if (mPosition >= mFrames.size()) mPosition = 0;

    BodySimulation::get().updateSkeleton(mFrames[mPosition++]);
}

void
SkeletonRecorder::save(const std::string& pFileName) const
{
    SerializeTools::save(serialize(), pFileName);
}

void
SkeletonRecorder::load(const std::string& pFileName)
{
    deserialize(SerializeTools::load(pFileName));
}

std::string
SkeletonRecorder::serialize() const
{
    json frames = json::array();
    for (const SkeletonTrackData& frame : mFrames)
    {
        json data = { { "Index", frames.size() }, { "Id", frame.mSkeletonId }, { "Valid", frame.mValid } };
        for (int jI = 0; jI < SkeletonTrackData::sJointCount; ++jI)
        {
            // the positions of an invisible person can be anything
            const Vectorf<3> position = frame.mValid ? frame.mPositions[jI] : Vectorf<3>(Vectorf<3>::Zero());
            data[Skeleton::jointName(static_cast<SkeletonJoint>(jI))] = { position.x(), position.y(), position.z() };
        }
        frames.push_back({ { "TrackData", data } });
    }

    const json skeleton = { { "SkeletonId", mFrames.empty() ? 0 : mFrames.front().mSkeletonId }, { "TrackDatas", frames } };
    json data;
    data["Skeletons"] = json::array();
    data["Skeletons"].push_back({ { "Skeleton", skeleton } });

    return JsonWriter::toText(data);
}

void
SkeletonRecorder::deserialize(const std::string& pText)
{
    const json data = JsonReader::parse(pText);
    std::vector<std::pair<int, SkeletonTrackData>> frames;

    for (const JsonReader& skeleton : JsonReader(data, "").objects("Skeletons", "Skeleton"))
    {
        for (const JsonReader& reader : skeleton.objects("TrackDatas", "TrackData"))
        {
            SkeletonTrackData frame;
            frame.mSkeletonId = reader.get<int>("Id");
            frame.mValid = reader.get<bool>("Valid");
            for (int jI = 0; jI < SkeletonTrackData::sJointCount; ++jI) frame.mPositions[jI] = reader.vector<3>(Skeleton::jointName(static_cast<SkeletonJoint>(jI)));
            frames.push_back({ reader.get<int>("Index"), frame });
        }
        break; // the original software always saved one skeleton
    }

    std::stable_sort(frames.begin(), frames.end(), [](const auto& pFrame1, const auto& pFrame2) { return pFrame1.first < pFrame2.first; });

    clear();
    for (const auto& frame : frames) mFrames.push_back(frame.second);
}
