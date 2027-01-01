/** \file dab_pl_sim_point_attraction.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <string>

namespace dab
{

namespace pl
{

class BodySegment;
class MassPoint;

/// Pulls a mass point of a body segment towards a position, always with the same force.
///
/// Attractions register themselves with the BodySimulation, and are deleted together with their segment.
/// They have no effect if there is no segment with this name, or if the segment has become too short.
class PointAttraction
{
public:
    friend class BodySimulation;

    /// If the segment is too short, its last mass point is used.
    PointAttraction(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, const Vectorf<3>& pPosition, float pForce);
    ~PointAttraction();

    PointAttraction(const PointAttraction& pAttraction) = delete;
    PointAttraction& operator=(const PointAttraction& pAttraction) = delete;

    const std::string& name() const { return mName; }
    const BodySegment* segment() const { return mBodySegment; }

    unsigned int massPointIndex() const { return mMassPointIndex; }
    void setMassPointIndex(unsigned int pMassPointIndex);
    const MassPoint* massPoint() const; ///< nullptr if there is none

    const Vectorf<3>& position() const { return mPosition; }
    void setPosition(const Vectorf<3>& pPosition) { mPosition = pPosition; }

    float force() const { return mForce; } ///< negative values push the point away
    void setForce(float pForce) { mForce = pForce; }

    /// Adds the force to the mass point.
    void update();

protected:
    std::string mName;
    BodySegment* mBodySegment;
    unsigned int mMassPointIndex;
    Vectorf<3> mPosition;
    float mForce;
};

} // namespace pl

} // namespace dab
