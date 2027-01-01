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
    void solve(const Vectorf<3>& pInputPosition, const Vectorf<3>& pInputVelocity, const Vectorf<3>& pInputAcceleration, Vectorf<3>& pOutputPosition, Vectorf<3>& pOutputVelocity) const override;
};

} // namespace pl

} // namespace dab
