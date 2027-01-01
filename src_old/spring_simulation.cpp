/** \file spring_simulation.cpp
 */

#include "spring_simulation.h"

#pragma mark EulerSolver implementation

EulerSolver::EulerSolver()
: mTimeStep(0.1)
{}

EulerSolver::~EulerSolver()
{}

void 
EulerSolver::setTimeStep( float pTimeStep )
{
	mTimeStep = pTimeStep;
}

#pragma mark LeapFrogSolver implementation

LeapFrogSolver::LeapFrogSolver()
: mTimeStep(0.1)
{}

LeapFrogSolver::~LeapFrogSolver()
{}

void 
LeapFrogSolver::setTimeStep( float pTimeStep )
{
	mTimeStep = pTimeStep;
}