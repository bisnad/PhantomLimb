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
#include "dab_pl_sim_ground.h"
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

/// What surrounds the springs.
enum class Medium
{
    /// The formulas of the original software. They are not physical: springs are pushed towards their first point,
    /// whatever the direction of a stroke is. This makes swimming easy. Used by all original creatures.
    Original,

    /// A thick fluid at rest, in which nothing glides on. It resists any movement of a spring, and more so across the
    /// spring than along it (resistive force theory). That is the only thing creatures can swim with. It never adds
    /// energy, and it doesn't matter how the body is divided into springs. The forces within a creature are
    /// physical, too, if it only has AngleSprings: then, it can't move or turn without the medium.
    ///
    /// Not included: whirls, the pressure of a fast flow, and the influence of one part of the body on the flow at
    /// another one.
    Physical
};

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

    /// Corrects the movement of a mass point since the old position, if it touches something. Returns whether it does.
    using CollideFunction = std::function<bool(MassPoint& pPoint, const Vectorf<3>& pOldPosition, float pTimeStep)>;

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

    Medium medium() const { return mMedium; }
    void setMedium(Medium pMedium) { mMedium = pMedium; }

    /// A force in the original medium, and an acceleration in the physical one. There, use a smaller gravity for
    /// bodies that are partly carried by the fluid.
    const Vectorf<3>& gravity() const { return mGravity; }
    void setGravity(const Vectorf<3>& pGravity) { mGravity = pGravity; }

    // only for the original medium
    float damping() const { return mDamping; }
    void setDamping(float pDamping) { mDamping = pDamping; }
    float viscosityScale() const { return mViscosityScale; }
    void setViscosityScale(float pViscosityScale) { mViscosityScale = pViscosityScale; }
    float propulsionScale() const { return mPropulsionScale; }
    void setPropulsionScale(float pPropulsionScale) { mPropulsionScale = pPropulsionScale; }

    // only for the physical medium

    /// Resistance against movements along a spring, for a length and speed of 1.
    float drag() const { return mDrag; }
    void setDrag(float pDrag) { mDrag = pDrag; }
    /// How much larger the resistance across a spring is. 2 is the theoretical value for thin, smooth bodies. With 1,
    /// waves don't lead anywhere. Larger values make it easier, as if the body had fins.
    float dragRatio() const { return mDragRatio; }
    void setDragRatio(float pDragRatio) { mDragRatio = pDragRatio; }

    const Ground& ground() const { return mGround; }
    Ground& ground() { return mGround; }

    // these functions add forces to the mass points
    void updateLength();
    void updateDir();
    void updateAngle();
    void updateGravity();
    void updateMedium(); ///< calls those of the next functions that belong to the medium
    void updateDamping();
    void updatePropulsion();
    void updateDrag();

    /// Moves all mass points forward by one time step of the solver.
    ///
    /// The solver calls pAddForces whenever it needs the forces, possibly several times per step and
    /// for positions that it only tries out. Therefore pAddForces must do nothing but add forces. In
    /// particular, it must not change positions, such as for collisions, or add or remove springs.
    ///
    /// Forces that were added to mass points before the call act during the whole step.
    /// All forces are cleared at the end.
    ///
    /// If the ground is active, or if pCollide is used for friction, pAddForces must add all forces, because friction
    /// depends on all of them together.
    /// The forces from pAddForces are multiplied by pForceScale.
    void solve(const Solver& pSolver, const ForceFunction& pAddForces, float pForceScale = 1.0f, const CollideFunction& pCollide = CollideFunction());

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
    Medium mMedium = Medium::Original;
    float mDrag = 3.0f; ///< for springs of the usual length, similar to the original damping
    float mDragRatio = 2.0f;
    Ground mGround;
};

using SpringSimulation3D = SpringSimulation;

} // namespace pl

} // namespace dab
