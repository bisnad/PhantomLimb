/** \file dab_pl_sim_leapfrog_solver.cpp
*/

#include "dab_pl_sim_leapfrog_solver.h"

using namespace dab;
using namespace dab::pl;

LeapFrogSolver::LeapFrogSolver()
: mTimeStep(0.1f)
{}

void
LeapFrogSolver::solve(const Vectorf<3>& pInputPosition, const Vectorf<3>& pInputVelocity, const Vectorf<3>& pInputAcceleration, Vectorf<3>& pOutputPosition, Vectorf<3>& pOutputVelocity) const
{
    pOutputVelocity = pInputVelocity + pInputAcceleration * mTimeStep;
    pOutputPosition = pInputPosition + pOutputVelocity * mTimeStep;
}
