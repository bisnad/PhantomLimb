/** \file dab_pl_scene_rain.cpp
*/

#include "dab_pl_scene_rain.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <random>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Turns a creature around its root.
void
rotate(int pCreatureIndex, float pAngle)
{
    BodySimulation& simulation = BodySimulation::get();
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(pAngle, Vectorf<3>::UnitZ()).toRotationMatrix();
    const std::string prefix = "creature" + std::to_string(pCreatureIndex) + "_";
    const Vectorf<3> root = simulation.bodySegment(Scene::segmentName(pCreatureIndex, 0))->massPoint(0)->position();
    for (BodySegment* segment : simulation.bodySegments())
    {
        if (segment->name().compare(0, prefix.size(), prefix) != 0) continue;

        for (DirSpring* spring : segment->springs()) // each point except the root is the end of one spring
        {
            MassPoint* point = spring->massPoint2();
            point->setPosition(root + rotation * (point->position() - root));
            point->setVelocity(Vectorf<3>::Zero());
        }
    }
}

} // namespace

void
RainScene::buildScene(const std::string& pDataFolder)
{
    mSettings.load(pDataFolder, "rain.json");
    if (mSettings.creatures().size() != 1) throw SerializeException("scenes/rain.json: Creatures must contain one kind of creatures");
    const SceneSettings::Creatures& drops = mSettings.creatures()[0];
    mSettings.build();

    BodySimulation& simulation = BodySimulation::get();
    std::mt19937 generator(drops.mRandomSeed); // the same places each time
    std::uniform_real_distribution<float> x(drops.mMin.x(), drops.mMax.x()), y(drops.mMin.y(), drops.mMax.y()), angle(0.0f, 6.2831853f);
    for (int index = 0; index < drops.mCount; ++index)
    {
        const float startX = x(generator); // the order of arguments isn't defined
        const float startY = y(generator);
        SerializeTools::get().restoreCreature(drops.mFile, "creature" + std::to_string(index), Vectorf<3>(startX, startY, 0.0f), Vectorf<3>::UnitX(), drops.mScale);
        if (simulation.bodySegment(segmentName(index, 0)) == nullptr) throw SerializeException(drops.mFile + " has no segment0");
    }

    for (BodySegment* segment : simulation.bodySegments())
    {
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
            if (lengthMotor == nullptr) continue;

            if (drops.mMotorMinLength >= 0.0f) lengthMotor->setMinLength(drops.mMotorMinLength);
            if (drops.mMotorMaxLength >= 0.0f) lengthMotor->setMaxLength(drops.mMotorMaxLength);
        }
        if (drops.mSpringLengthStiffness >= 0.0f) segment->setSpringLengthStiffness(-1, drops.mSpringLengthStiffness);
        straighten(*segment); // the springs in the file are much longer
    }

    for (int index = 0; index < drops.mCount; ++index) rotate(index, angle(generator)); // each one gets its own direction
    SpringSimulation::get().update();
    for (const std::string& boundary : drops.mBoundaries) simulation.addBoundaryAssignment(boundary);
}
