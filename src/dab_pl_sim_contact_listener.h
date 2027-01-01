/** \file dab_pl_sim_contact_listener.h
*/

#pragma once

#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

class BodySegment;
class Boundary;

/// Is told when creatures touch a boundary. See BodySimulation::setContactListener().
class ContactListener
{
public:
    virtual ~ContactListener() = default;

    /// pPosition is the point on the boundary to which the mass point is moved.
    virtual void onCollision(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition) = 0;
    virtual void onRepulsion(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition, const Vectorf<3>& pForce) = 0;
};

} // namespace pl

} // namespace dab
