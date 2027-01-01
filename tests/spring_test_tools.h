/** \file spring_test_tools.h
*   Helpers shared by the spring tests.
*/

#pragma once

#include "dab_pl_sim_spring_simulation.h"

#include <vector>

namespace spring_test
{

typedef dab::pl::Vectorf<3> Vec3;

// values used by the creature files of the original software
const float sMass = 0.1f;
const float sLength = 0.03f;
const float sStiffness = 0.3f;
const float sDirStiffness = 0.3f;
const float sDamping = 0.3f;
const float sTimeStep = 0.05f;

/// A simulation that owns its springs. Deleting a spring also deletes mass points that no other spring uses.
class TestSimulation
{
public:
    TestSimulation()
    : solver(&leapFrog)
    {
        leapFrog.setTimeStep(sTimeStep);
    }

    ~TestSimulation()
    {
        for (dab::pl::Spring3D* spring : springs)
        {
            sim.removeSpring(spring);
            delete spring;
        }
    }

    dab::pl::DirSpring3D* add(dab::pl::MassPoint3D* pPoint1, dab::pl::MassPoint3D* pPoint2, const Vec3& pRestDir,
        float pRestLength = sLength, float pStiffness = sStiffness, float pDirStiffness = sDirStiffness, float pDamping = sDamping)
    {
        dab::pl::DirSpring3D* spring = new dab::pl::DirSpring3D(pPoint1, pPoint2, pRestLength, pStiffness, pRestDir, pDirStiffness, pDamping);
        springs.push_back(spring);
        sim.addSpring(spring);
        return spring;
    }

    dab::pl::AngledSpring3D* addAngled(dab::pl::MassPoint3D* pPoint1, dab::pl::MassPoint3D* pPoint2, float pRestAngle1, float pRestAngle2 = 0.0f,
        float pRestLength = sLength, float pStiffness = sStiffness, float pAngleStiffness = sDirStiffness, float pDamping = sDamping)
    {
        dab::pl::AngledSpring3D* spring = new dab::pl::AngledSpring3D(pPoint1, pPoint2, pRestLength, pStiffness, pRestAngle1, pRestAngle2, pAngleStiffness, pDamping);
        springs.push_back(spring);
        sim.addSpring(spring);
        return spring;
    }

    /// One simulation step, in the same order as in BodySimulation::update().
    void step()
    {
        solve([this]
        {
            sim.updateGravity();
            sim.updateDamping();
            sim.updatePropulsion();
            sim.updateLength();
        });
        solve([this]
        {
            sim.updateDir();
            sim.updateAngle();
        });
    }

    void solve(const dab::pl::SpringSimulation3D::ForceFunction& pAddForces)
    {
        sim.solve(*solver, pAddForces);
    }

    dab::pl::SpringSimulation3D sim;
    dab::pl::LeapFrogSolver leapFrog;
    dab::pl::Solver* solver; ///< leapfrog, unless a test changes it
    std::vector<dab::pl::Spring3D*> springs;
};

/// A straight chain of 8 springs that wants to bend, with a side branch of 2 springs. The root is fixed.
class ReferenceCreature : public TestSimulation
{
public:
    ReferenceCreature()
    {
        using dab::pl::MassPoint3D;

        sim.setGravity(Vec3(0.0002f, -0.001f, 0.0003f));
        sim.setDamping(0.02f);
        sim.setPropulsionScale(0.1f); // much stronger propulsion (0.5) makes this creature unstable
        sim.setViscosityScale(0.1f);

        MassPoint3D* point = new MassPoint3D(0.0f, Vec3::Zero());
        MassPoint3D* branchPoint = nullptr;

        for (int i = 0; i < 8; ++i)
        {
            MassPoint3D* next = new MassPoint3D(sMass, Vec3(sLength * float(i + 1), 0.0f, 0.0f));
            next->setVelocity(Vec3(0.0f, 0.01f * float(i), -0.005f * float(i)));
            add(point, next, i == 0 ? Vec3(1.0f, 0.0f, 0.0f) : Vec3(1.0f, 0.2f, 0.1f).normalized());
            point = next;
            if (i == 3) branchPoint = next;
        }
        tip = point;

        for (int i = 0; i < 2; ++i)
        {
            MassPoint3D* next = new MassPoint3D(sMass, branchPoint->position() + Vec3(0.0f, 0.0f, sLength));
            add(branchPoint, next, i == 0 ? Vec3(0.0f, 0.0f, 1.0f) : Vec3(1.0f, -0.3f, 0.0f).normalized());
            branchPoint = next;
        }
        branchTip = branchPoint;
    }

    dab::pl::MassPoint3D* tip;
    dab::pl::MassPoint3D* branchTip;
};

} // namespace spring_test
