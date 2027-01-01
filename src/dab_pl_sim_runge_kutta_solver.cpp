/** \file dab_pl_sim_runge_kutta_solver.cpp
*/

#include "dab_pl_sim_runge_kutta_solver.h"

using namespace dab;
using namespace dab::pl;

void
RungeKuttaSolver::solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const
{
    const float halfStep = 0.5f * mTimeStep;
    Vectors accelerations1, accelerations2, accelerations3, accelerations4;

    // start of the step
    pCalcAccelerations(pPositions, pVelocities, accelerations1);

    // middle of the step, two estimates
    const Vectors positions2 = pPositions + pVelocities * halfStep;
    const Vectors velocities2 = pVelocities + accelerations1 * halfStep;
    pCalcAccelerations(positions2, velocities2, accelerations2);

    const Vectors positions3 = pPositions + velocities2 * halfStep;
    const Vectors velocities3 = pVelocities + accelerations2 * halfStep;
    pCalcAccelerations(positions3, velocities3, accelerations3);

    // end of the step
    const Vectors positions4 = pPositions + velocities3 * mTimeStep;
    const Vectors velocities4 = pVelocities + accelerations3 * mTimeStep;
    pCalcAccelerations(positions4, velocities4, accelerations4);

    pPositions += (pVelocities + 2.0f * velocities2 + 2.0f * velocities3 + velocities4) * (mTimeStep / 6.0f);
    pVelocities += (accelerations1 + 2.0f * accelerations2 + 2.0f * accelerations3 + accelerations4) * (mTimeStep / 6.0f);
}
