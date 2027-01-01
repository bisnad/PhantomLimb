/** \file dab_pl_sim_solver.h
*/

#pragma once

#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

/// Base class for the numerical integration of mass points.
///
/// To add a solver, derive from this class and implement solve(). It receives the acceleration at the
/// start of the step only. Solvers that need the forces at several moments within a step, such as
/// Runge-Kutta 4, do not fit this interface.
class Solver
{
public:
    virtual ~Solver() = default;

    float timeStep() const { return mTimeStep; }
    void setTimeStep(float pTimeStep) { mTimeStep = pTimeStep; }

    /// Calculates the position and velocity of one point after a time step.
    /// The outputs must be different variables than the inputs.
    virtual void solve(const Vectorf<3>& pInputPosition, const Vectorf<3>& pInputVelocity, const Vectorf<3>& pInputAcceleration, Vectorf<3>& pOutputPosition, Vectorf<3>& pOutputVelocity) const = 0;

protected:
    float mTimeStep = 0.1f;
};

} // namespace pl

} // namespace dab
