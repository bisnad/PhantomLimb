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

    // gait, in steps of the simulation and in radians

    int mPeriod = 20; ///< each leg makes one step in this time
    int mLiftDuration = 5;
    float mSwingAngle = 0.5f; ///< forward and backward
    float mLiftAngle = 0.8f;
    float mMotorSpeed = 0.6f; ///< effect scale of the motors, 0 to 1
};

/// Creates a creature with six legs that stands on a ground: it is not flat, and the Y axis points upwards.
/// It walks along the X axis. Its springs are always angled springs.
class WalkerBuilder
{
public:
    /// The trunk "<prefix>segment0" and the legs "<prefix>segment1" to "<prefix>segment6". Legs with odd numbers are
    /// on the side of the positive Z axis. The feet stand at pGroundHeight.
    static void buildBody(const std::string& pPrefix, float pGroundHeight, const WalkerSettings& pSettings = WalkerSettings());

    /// A box with friction, in which the walker can walk. Its floor is at pGroundHeight, and the walker starts in the
    /// middle. Add it to the BodySimulation, and assign it to the walker.
    static Boundary box(const std::string& pName, float pGroundHeight, float pSize = 2.0f);

    /// A simple neural network for this body, as a starting point for the evolution.
    ///
    /// As in insects, three legs support the body while the other three move forward. Each of these two groups has a
    /// clock neuron. Its activity increases slowly, which moves the legs backward, until it fires and starts again. The
    /// signal goes to a lift neuron, which bends the knees while the legs return.
    ///
    /// Each foot has a touch sensor. Its neuron is connected to these four neurons, but the connections have no effect
    /// at first (their scale is zero). Evolution can find out how to use them.
    static void buildGait(const std::string& pPrefix, const WalkerSettings& pSettings = WalkerSettings());
};

} // namespace pl

} // namespace dab
