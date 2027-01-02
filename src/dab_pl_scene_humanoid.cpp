/** \file dab_pl_scene_humanoid.cpp
*/

#include "dab_pl_scene_humanoid.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_skeleton_attachment.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sCreature = "creature0";

const int sSegmentCount = 5; // spine, left arm, right arm, left leg, right leg
const int sSpringCount = 4;

/// For the names in the settings file.
std::string partName(int pSegment) { return pSegment == 0 ? "Spine" : pSegment < 3 ? "Arm" : "Leg"; }

/// Turns the preferred direction of the first spring by 180 degrees around the z axis.
void turnUpsideDown()
{
    const auto turn = [](const Vectorf<3>& pDirection) { return Vectorf<3>(-pDirection.x(), -pDirection.y(), pDirection.z()); };
    const BodySegment* spine = BodySimulation::get().bodySegment(sCreature + "_segment0");
    const DirSpring* first = spine->springs().front();
    for (MotorNeuron* motor : spine->motorNeurons())
    {
        DirMotor* dirMotor = dynamic_cast<DirMotor*>(motor);
        if (dirMotor == nullptr || dirMotor->spring() != first) continue;
        dirMotor->setMinDirection(turn(dirMotor->minDirection()));
        dirMotor->setMaxDirection(turn(dirMotor->maxDirection()));
    }
    for (SensorNeuron* sensor : spine->sensorNeurons())
    {
        DirSensor* dirSensor = dynamic_cast<DirSensor*>(sensor);
        if (dirSensor == nullptr || dirSensor->spring() != first) continue;
        dirSensor->setMinDirection(turn(dirSensor->minDirection()));
        dirSensor->setMaxDirection(turn(dirSensor->maxDirection()));
    }
}

} // namespace

std::vector<SceneSettings::SpecialKey>
HumanoidScene::specialKeys() const
{
    using Type = SceneSettings::SpecialKey::Type;
    std::vector<SceneSettings::SpecialKey> keys = { { "SpineGrowTimes", Type::Number, sSpringCount }, { "LimbGrowTime" }, { "Grown", Type::Switch }, { "Attached", Type::Switch } };
    for (const char* part : { "Spine", "Arm", "Leg" })
    {
        keys.push_back({ part + std::string("Lengths"), Type::Number, sSpringCount });
        keys.push_back({ part + std::string("Joints"), Type::Text, sSpringCount });
    }
    return keys;
}

float
HumanoidScene::growTime() const
{
    float time = sSpringCount * mSettings.number("LimbGrowTime");
    for (float spine : mSettings.numbers("SpineGrowTimes")) time += spine;
    return time;
}

void
HumanoidScene::setLengths(float pGrowTime) const
{
    const std::vector<float>& spineTimes = mSettings.numbers("SpineGrowTimes");
    const float limbTime = mSettings.number("LimbGrowTime");
    for (int segmentIndex = 0; segmentIndex < sSegmentCount; ++segmentIndex)
    {
        const BodySegment* segment = BodySimulation::get().bodySegment(segmentName(0, segmentIndex));
        if (segment == nullptr) continue;
        const std::vector<float>& lengths = mSettings.numbers(partName(segmentIndex) + "Lengths");
        for (MotorNeuron* motor : segment->motorNeurons())
        {
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
            if (lengthMotor == nullptr) continue;
            const auto& springs = segment->springs();
            const int spring = static_cast<int>(std::find(springs.begin(), springs.end(), lengthMotor->spring()) - springs.begin());
            if (spring >= sSpringCount) continue;

            // springs grow one after the other, and the limbs after the spine
            float start = 0.0f;
            for (int i = 0; i < (segmentIndex == 0 ? spring : sSpringCount); ++i) start += spineTimes[i];
            if (segmentIndex > 0) start += spring * limbTime;
            const float duration = std::max(0.001f, segmentIndex == 0 ? spineTimes[spring] : limbTime);
            const float grown = std::max(0.0f, std::min(1.0f, (pGrowTime - start) / duration));

            // nearly no influence of the neuron
            lengthMotor->setMinLength(lengths[spring] * grown);
            lengthMotor->setMaxLength(lengthMotor->minLength() + 0.001f);
        }
    }
}

void
HumanoidScene::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    if (simulation.bodySegment(segmentName(0, 0)) == nullptr) return; // can be removed with OSC commands

    mSettings.applyState(pFromState, pToState, pMix);
    CreatureSettingsManager::get().apply(mSettings.states()[pFromState].mCreatureSettings, mSettings.states()[pToState].mCreatureSettings, sCreature, pMix);

    // shrinks in the opposite order
    const bool wasGrown = mSettings.on("Grown", pFromState), isGrown = mSettings.on("Grown", pToState);
    const float progress = wasGrown == isGrown ? (isGrown ? 1.0f : 0.0f) : (isGrown ? pMix : 1.0f - pMix);
    setLengths(progress * growTime());

    // Keeps very short springs straight. Otherwise, joints can overtake each other during growth, and a spring that points
    // exactly backwards would stay like this. The movements are too small to be visible.
    for (int segmentIndex = 0; segmentIndex < sSegmentCount && isGrown && !wasGrown; ++segmentIndex)
    {
        const BodySegment* segment = simulation.bodySegment(segmentName(0, segmentIndex));
        if (segment != nullptr) straighten(*segment, 0.01f);
    }

    const std::string sides[sSegmentCount] = { "", "Left", "Right", "Left", "Right" };
    for (int segmentIndex = 0; segmentIndex < sSegmentCount; ++segmentIndex)
    {
        const std::vector<std::string>& joints = mSettings.texts(partName(segmentIndex) + "Joints");
        for (int point = 0; point < sSpringCount; ++point)
        {
            if (joints[point].empty()) continue;
            const std::string joint = sides[segmentIndex] + joints[point];
            SkeletonAttachment* attachment = simulation.skeletonAttachment("skelAttachment_" + joint);
            if (!mSettings.on("Attached", pToState))
            {
                delete attachment;
                continue;
            }

            if (attachment == nullptr)
            {
                if (simulation.bodySegment(segmentName(0, segmentIndex)) == nullptr) continue;
                attachment = new SkeletonAttachment("skelAttachment_" + joint, segmentName(0, segmentIndex), point, 0, joint);
            }
            attachment->setStiffness(mSettings.on("Attached", pFromState) ? 1.0f : pMix * pMix * pMix); // gets there slowly
        }
    }
}

void
HumanoidScene::buildScene()
{
    restoreCreatures(sSegmentCount);

    // all settings get the same size. The creatures in the files stand on their heads, because y points downwards
    CreatureSettingsManager& manager = CreatureSettingsManager::get();
    turnUpsideDown();
    setLengths(growTime());
    manager.storeCreature("settings0", sCreature); // with the values of the scene
    for (const auto& settings : mSettings.creatureSettings())
    {
        manager.store(settings.first, settings.second);
        manager.apply(settings.first, sCreature);
        turnUpsideDown();
        setLengths(growTime());
        manager.storeCreature(settings.first, sCreature);
    }

    applyState(0, 0, 1.0f);
}
