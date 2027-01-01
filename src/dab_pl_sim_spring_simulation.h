/** \file dab_pl_sim_spring_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 11/15/11.
 *  Copyright 2011 __MyCompanyName__. All rights reserved.
 *
 */

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_angle_spring.h"
#include "dab_pl_sim_solver.h"
#include "dab_pl_sim_euler_solver.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_runge_kutta_solver.h"

#include <functional>
#include <vector>

namespace dab
{

namespace pl
{

/// Calculates the forces in a network of springs and moves its mass points.
/// The simulation does not own the springs.
///
/// Example for one step:
///
///     simulation.solve(solver, [&]
///     {
///         simulation.updateGravity();
///         simulation.updateLength();
///     });
class SpringSimulation : public Singleton<SpringSimulation>
{
public:
    /// Adds forces to the mass points, based on their current positions and velocities.
    using ForceFunction = std::function<void()>;

    SpringSimulation();

    /// Switches between 3D (the default) and 2D. Changing to planar moves all points to z = 0.
    SimulationSpace space() const { return mSpace; }
    void setSpace(SimulationSpace pSpace);

    const std::vector<MassPoint*>& massPoints() const { return mMassPoints; }
    std::vector<MassPoint*>& massPoints() { return mMassPoints; }
    const std::vector<Spring*>& springs() const { return mSprings; }
    std::vector<Spring*>& springs() { return mSprings; }
    /// Without the angled springs, which have their own list.
    const std::vector<DirSpring*>& dirSprings() const { return mDirSprings; }
    std::vector<DirSpring*>& dirSprings() { return mDirSprings; }

    const std::vector<AngleSpring*>& angleSprings() const { return mAngleSprings; }
    std::vector<AngleSpring*>& angleSprings() { return mAngleSprings; }

    void addSpring(Spring* pSpring);
    void addSpring(DirSpring* pSpring);
    void addSpring(AngleSpring* pSpring);

    /// Removes any kind of spring, and the mass points that no other spring uses.
    void removeSpring(Spring* pSpring);

    /// Puts pNewSpring, which connects the same mass points, in the place of pOldSpring. Doesn't delete pOldSpring.
    void replaceSpring(Spring* pOldSpring, DirSpring* pNewSpring);

    void addMassPoint(MassPoint* pMassPoint);
    void removeMassPoint(MassPoint* pMassPoint);

    const Vectorf<3>& gravity() const { return mGravity; }
    void setGravity(const Vectorf<3>& pGravity) { mGravity = pGravity; }
    float damping() const { return mDamping; }
    void setDamping(float pDamping) { mDamping = pDamping; }
    float viscosityScale() const { return mViscosityScale; }
    void setViscosityScale(float pViscosityScale) { mViscosityScale = pViscosityScale; }
    float propulsionScale() const { return mPropulsionScale; }
    void setPropulsionScale(float pPropulsionScale) { mPropulsionScale = pPropulsionScale; }

    // these functions add forces to the mass points
    void updateLength();
    void updateDir();
    void updateAngle();
    void updateGravity();
    void updateDamping();
    void updatePropulsion();

    /// Moves all mass points forward by one time step of the solver.
    ///
    /// The solver calls pAddForces whenever it needs the forces, possibly several times per step and
    /// for positions that it only tries out. Therefore pAddForces must do nothing but add forces. In
    /// particular, it must not change positions, such as for collisions, or add or remove springs.
    ///
    /// Forces that were added to mass points before the call act during the whole step.
    /// All forces are cleared at the end.
    void solve(const Solver& pSolver, const ForceFunction& pAddForces);

    /// Call this after changing positions from outside, so that the springs are up to date.
    void update();

protected:
    bool checkMassPointInSpring(const MassPoint* pMassPoint) const;

    void updateSprings();
    void addGyroscopicForce(AngleSpring* pSpring) const;

    /// Moves a point to the XY plane, if the space is planar.
    void keepInSpace(MassPoint* pMassPoint) const;

    std::vector<MassPoint*> mMassPoints;
    std::vector<Spring*> mSprings; ///< all springs, including the directional and angled ones
    std::vector<DirSpring*> mDirSprings;
    std::vector<AngleSpring*> mAngleSprings;

    // only used within solve()
    std::vector<MassPoint*> mMovingPoints;
    std::vector<AngleSpring*> mRollingSprings;

    SimulationSpace mSpace;

    Vectorf<3> mGravity;
    float mDamping;
    float mViscosityScale;
    float mPropulsionScale;
};

using SpringSimulation3D = SpringSimulation;

} // namespace pl

} // namespace dab
