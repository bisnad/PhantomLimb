/** \file dab_pl_sim_euler_solver.cpp
*/

#include "dab_pl_sim_euler_solver.h"

using namespace dab;
using namespace dab::pl;

void
EulerSolver::solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const
{
    Vectors accelerations;
    pCalcAccelerations(pPositions, pVelocities, accelerations);

    pPositions += pVelocities * mTimeStep;
    pVelocities += accelerations * mTimeStep;
}
