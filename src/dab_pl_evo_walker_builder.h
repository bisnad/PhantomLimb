/** \file dab_pl_evo_walker_builder.h
*/

#pragma once

#include "dab_pl_sim_boundary.h"

#include <string>

namespace dab
{

namespace pl
{

/// The values were chosen for a gravity of 0.001 and a friction of 0.8, in a physical medium with a drag of 0.05.
struct WalkerSettings
{
    float mSpringLength = 0.03f;
    float mStiffness = 2.0f; ///< of the joints, which have to carry the body
    float mAntennaStiffness = 0.5f; ///< they bend when they touch something

    // Mass of single points. Weight at the front slows the gait down, so the antennae and the front of the trunk are
    // light, and the rear is heavier. With 0.02 and less for the antennae, the simulation can become unstable.

    float mAntennaMass = 0.03f;
    float mFrontMass = 0.03f;
    float mRearMass = 0.15f;

    // gait, in steps of the simulation and in radians

    int mPeriod = 20; ///< each leg makes one step in this time
    int mLiftDuration = 5;
    float mSwingAngle = 0.5f; ///< forward and backward
    float mLiftAngle = 0.8f;
    float mMotorSpeed = 0.6f; ///< effect scale of the motors, 0 to 1
};

/// Creates a creature with six legs and two antennae that stands on a ground: it is not flat, and the Y axis points upwards.
/// It walks along the X axis. Its springs are always angled springs.
class WalkerBuilder
{
public:
    /// The trunk "<prefix>segment0" and the legs "<prefix>segment1" to "<prefix>segment6". Legs with odd numbers are
    /// on the side of the positive Z axis. The feet stand at pGroundHeight.
    ///
    /// The antennae "<prefix>antenna1" (positive Z) and "<prefix>antenna2" are segments at the front of the trunk. They
    /// point forward and outward, and don't touch the ground.
    static void buildBody(const std::string& pPrefix, float pGroundHeight, const WalkerSettings& pSettings = WalkerSettings());

    /// A box with friction, in which the walker can walk. Its floor is at pGroundHeight, and the walker starts in the
    /// middle. Add it to the BodySimulation, and assign it to the walker. With the default size, the gait gets to a
    /// wall within about 10 seconds, so that an evolution can find out what to do there. It is too small for a DistanceFitness.
    static Boundary box(const std::string& pName, float pGroundHeight, float pSize = 1.2f);

    /// A simple neural network for this body, as a starting point for the evolution.
    ///
    /// As in insects, three legs support the body while the other three move forward. Each of these two groups has a
    /// clock neuron. Its activity increases slowly, which moves the legs backward, until it fires and starts again. The
    /// signal goes to a lift neuron, which bends the knees while the legs return.
    ///
    /// The legs on both sides have their own neurons ("<prefix>rightClockNeuron0", "<prefix>leftLiftNeuron1" ...), which
    /// run in step. Right is the side of the positive Z axis. If the clocks of one side are inhibited, its legs stop, and
    /// the walker turns to this side.
    ///
    /// Each foot and each antenna has a touch sensor. Its neuron is connected to these eight neurons, but the connections
    /// have no effect at first (their scale is zero). Evolution can find out how to use them.
    static void buildGait(const std::string& pPrefix, const WalkerSettings& pSettings = WalkerSettings());
};

} // namespace pl

} // namespace dab
