/** \file dab_pl_sim_leapfrog_solver.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_solver.h"

namespace dab
{

namespace pl
{

/// The new velocity is used to calculate the new position. This is the solver of the original software.
class LeapFrogSolver : public Solver, public Singleton<LeapFrogSolver>
{
public:
    void solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const override;
};

} // namespace pl

} // namespace dab
