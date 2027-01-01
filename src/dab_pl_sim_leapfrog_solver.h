/** \file dab_pl_sim_leapfrog_solver.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

/// Numerical integration. The new velocity is used to calculate the new position.
class LeapFrogSolver : public Singleton<LeapFrogSolver>
{
public:
    LeapFrogSolver();

    void setTimeStep(float pTimeStep) { mTimeStep = pTimeStep; }

    void solve(const Vectorf<3>& pInputPosition, const Vectorf<3>& pInputVelocity, const Vectorf<3>& pInputAcceleration, Vectorf<3>& pOutputPosition, Vectorf<3>& pOutputVelocity) const;

protected:
    float mTimeStep;
};

} // namespace pl

} // namespace dab
