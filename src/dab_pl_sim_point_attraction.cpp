/** \file dab_pl_sim_point_attraction.cpp
*/

#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

PointAttraction::PointAttraction(const std::string& pName, const std::string& pSegmentName, unsigned int pMassPointIndex, const Vectorf<3>& pPosition, float pForce)
: mName(pName)
, mBodySegment(BodySimulation::get().bodySegment(pSegmentName))
, mMassPointIndex(0)
, mPosition(pPosition)
, mForce(pForce)
{
    setMassPointIndex(pMassPointIndex);
    BodySimulation::get().addPointAttraction(this);
}

PointAttraction::~PointAttraction()
{
    BodySimulation::get().removePointAttraction(this);
}

void
PointAttraction::setMassPointIndex(unsigned int pMassPointIndex)
{
    mMassPointIndex = pMassPointIndex;

    // a segment without springs can still grow
    if (mBodySegment == nullptr || mBodySegment->springs().empty()) return;
    mMassPointIndex = std::min(mMassPointIndex, static_cast<unsigned int>(mBodySegment->springs().size()));
}

const MassPoint*
PointAttraction::massPoint() const
{
    return mBodySegment != nullptr ? mBodySegment->massPoint(mMassPointIndex) : nullptr;
}

void
PointAttraction::update()
{
    if (mBodySegment == nullptr) return;

    MassPoint* massPoint = mBodySegment->massPoint(mMassPointIndex);
    if (massPoint != nullptr) massPoint->addForce((mPosition - massPoint->position()).normalized() * mForce);
}
