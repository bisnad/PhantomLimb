/** \file dab_pl_sim_runge_kutta_solver.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_solver.h"

namespace dab
{

namespace pl
{

/// Classical fourth order Runge-Kutta method (RK4). Much more accurate than the other solvers, but
/// calculates the forces four times per step.
class RungeKuttaSolver : public Solver, public Singleton<RungeKuttaSolver>
{
public:
    void solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const override;
};

} // namespace pl

} // namespace dab
