/** \file dab_pl_sim_euler_solver.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_solver.h"

namespace dab
{

namespace pl
{

/// The old velocity is used to calculate the new position. Less stable than LeapFrogSolver: it adds energy
/// to the system, so it needs smaller time steps or more damping.
class EulerSolver : public Solver, public Singleton<EulerSolver>
{
public:
    void solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const override;
};

} // namespace pl

} // namespace dab
