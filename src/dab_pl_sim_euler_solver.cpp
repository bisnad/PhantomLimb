/** \file dab_pl_sim_euler_solver.cpp
*/

#include "dab_pl_sim_euler_solver.h"

using namespace dab;
using namespace dab::pl;

void
EulerSolver::solve(const Vectorf<3>& pInputPosition, const Vectorf<3>& pInputVelocity, const Vectorf<3>& pInputAcceleration, Vectorf<3>& pOutputPosition, Vectorf<3>& pOutputVelocity) const
{
    pOutputVelocity = pInputVelocity + pInputAcceleration * mTimeStep;
    pOutputPosition = pInputPosition + pInputVelocity * mTimeStep;
}
