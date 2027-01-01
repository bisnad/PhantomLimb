/** \file dab_pl_sim_surface_contact.h
*/

#pragma once

#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

/// Contact of mass points with a flat surface. Used by Ground and Boundary.
///
/// Points don't bounce, and nothing holds them back when they are lifted. Friction follows Coulomb's law: a point
/// stands still as long as the force that pulls it along the surface is not larger than the friction times the force
/// that presses it onto the surface. Otherwise, it slides, and is slowed down by this largest possible force.
class SurfaceContact
{
public:
    /// Corrects the movement of a point during one time step. Returns whether the point touches the surface.
    ///
    /// pNormal has a length of 1 and points to the side where the point can be. pHeight is the distance of the surface
    /// from the origin along the normal.
    static bool collide(const Vectorf<3>& pNormal, float pHeight, float pFriction, const Vectorf<3>& pOldPosition, Vectorf<3>& pPosition, Vectorf<3>& pVelocity, float pTimeStep);
};

} // namespace pl

} // namespace dab
