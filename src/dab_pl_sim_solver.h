/** \file dab_pl_sim_solver.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <functional>

namespace dab
{

namespace pl
{

/// Base class for the numerical integration of mass points.
/// To add a solver, derive from this class and implement solve().
class Solver
{
public:
    /// One vector per mass point, in columns.
    using Vectors = Eigen::Matrix3Xf;

    /// Calculates the accelerations for any positions and velocities. The arguments are: positions,
    /// velocities, and the resulting accelerations. A solver can call this as often as it needs to.
    using AccelerationFunction = std::function<void(const Vectors&, const Vectors&, Vectors&)>;

    virtual ~Solver() = default;

    float timeStep() const { return mTimeStep; }
    void setTimeStep(float pTimeStep) { mTimeStep = pTimeStep; }

    /// Moves the positions and velocities forward by one time step.
    virtual void solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const = 0;

protected:
    float mTimeStep = 0.1f;
};

} // namespace pl

} // namespace dab
