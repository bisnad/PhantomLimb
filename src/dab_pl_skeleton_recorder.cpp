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
SkeletonRecorder::record(const SkeletonTrackData& pData)
{
    if (!mFrames.empty() && *mFrames.front().mFormat != *pData.mFormat) clear();
    mFrames.push_back(pData);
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
    const std::shared_ptr<const SkeletonFormat> format = mFrames.empty() ? SkeletonFormat::standard() : mFrames.front().mFormat;
    const bool standard = *format == *SkeletonFormat::standard();

    json frames = json::array();
    for (const SkeletonTrackData& frame : mFrames)
    {
        json data = { { "Index", frames.size() }, { "Id", frame.mSkeletonId }, { "Valid", frame.mValid } };
        json positions = json::object();
        for (int jI = 0; jI < format->jointCount(); ++jI)
        {
            // the positions of an invisible person can be anything
            const Vectorf<3> position = frame.mValid ? frame.mPositions[jI] : Vectorf<3>(Vectorf<3>::Zero());
            positions[format->jointName(jI)] = { position.x(), position.y(), position.z() };
        }
        // joints of other formats can have any name, such as "Id"
        if (standard) data.update(positions);
        else data["Positions"] = positions;
        frames.push_back({ { "TrackData", data } });
    }

    json skeleton = { { "SkeletonId", mFrames.empty() ? 0 : mFrames.front().mSkeletonId }, { "TrackDatas", frames } };
    if (!standard) skeleton["Format"] = json::parse(format->serialize());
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
        const bool standard = !skeleton.has("Format");
        const std::shared_ptr<const SkeletonFormat> format = standard ? SkeletonFormat::standard() : SkeletonFormat::parse(skeleton.child("Format").text(), "");

        for (const JsonReader& reader : skeleton.objects("TrackDatas", "TrackData"))
        {
            SkeletonTrackData frame(format);
            const JsonReader positions = standard ? reader : reader.child("Positions");
            frame.mSkeletonId = reader.get<int>("Id");
            frame.mValid = reader.get<bool>("Valid");
            for (int jI = 0; jI < format->jointCount(); ++jI) frame.mPositions[jI] = positions.vector<3>(format->jointName(jI));
            frames.push_back({ reader.get<int>("Index"), frame });
        }
        break; // the original software always saved one skeleton
    }

    std::stable_sort(frames.begin(), frames.end(), [](const auto& pFrame1, const auto& pFrame2) { return pFrame1.first < pFrame2.first; });

    clear();
    for (const auto& frame : frames) mFrames.push_back(frame.second);
}
