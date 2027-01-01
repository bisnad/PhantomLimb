/** \file dab_pl_sim_leapfrog_solver.cpp
*/

#include "dab_pl_sim_leapfrog_solver.h"

using namespace dab;
using namespace dab::pl;

void
LeapFrogSolver::solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const
{
    Vectors accelerations;
    pCalcAccelerations(pPositions, pVelocities, accelerations);

    pVelocities += accelerations * mTimeStep;
    pPositions += pVelocities * mTimeStep;
}
