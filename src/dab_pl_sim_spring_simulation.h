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
#include "dab_pl_sim_leapfrog_solver.h"

#include <vector>

namespace dab
{

namespace pl
{

/// Calculates the forces in a network of springs and moves its mass points.
/// The simulation does not own the springs.
///
/// One step consists of: the update...() functions that add forces, then solve(), then update().
class SpringSimulation : public Singleton<SpringSimulation>
{
public:
    SpringSimulation();

    const std::vector<MassPoint*>& massPoints() const { return mMassPoints; }
    std::vector<MassPoint*>& massPoints() { return mMassPoints; }
    const std::vector<Spring*>& springs() const { return mSprings; }
    std::vector<Spring*>& springs() { return mSprings; }
    const std::vector<DirSpring*>& dirSprings() const { return mDirSprings; }
    std::vector<DirSpring*>& dirSprings() { return mDirSprings; }

    void addSpring(Spring* pSpring);
    void addSpring(DirSpring* pSpring);

    /// Removes any kind of spring, and the mass points that no other spring uses.
    void removeSpring(Spring* pSpring);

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
    void updateGravity();
    void updateDamping();
    void updatePropulsion();

    /// Calculates the next positions and velocities. They take effect with update().
    void solve(const LeapFrogSolver& pSolver);
    void update();

protected:
    bool checkMassPointInSpring(const MassPoint* pMassPoint) const;

    std::vector<MassPoint*> mMassPoints;
    std::vector<Spring*> mSprings; ///< all springs, including the directional ones
    std::vector<DirSpring*> mDirSprings;

    Vectorf<3> mGravity;
    float mDamping;
    float mViscosityScale;
    float mPropulsionScale;
};

using SpringSimulation3D = SpringSimulation;

} // namespace pl

} // namespace dab
