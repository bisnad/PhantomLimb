/** \file dab_pl_skeleton_recorder.h
*/

#pragma once

#include "dab_pl_sim_skeleton.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Records the movements of a tracked person, and plays them again and again. Creatures can evolve with a
/// recording instead of a real person.
///
/// Uses the same JSON files as the original software. Those with another skeleton format also contain the format. The functions for files throw a SerializeException if
/// something goes wrong.
class SkeletonRecorder
{
public:
    void clear();
    void record(const SkeletonTrackData& pData); ///< starts again if the format is not the same as before

    bool empty() const { return mFrames.empty(); }
    const std::vector<SkeletonTrackData>& frames() const { return mFrames; }

    void rewind() { mPosition = 0; }

    /// Moves the skeleton in the simulation to the next recorded position. Starts again after the last one.
    void play();

    void save(const std::string& pFileName) const;
    void load(const std::string& pFileName);

    // the same as text

    std::string serialize() const;
    void deserialize(const std::string& pText);

protected:
    std::vector<SkeletonTrackData> mFrames;
    size_t mPosition = 0;
};

} // namespace pl

} // namespace dab
