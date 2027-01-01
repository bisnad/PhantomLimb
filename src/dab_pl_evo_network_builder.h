/** \file dab_pl_evo_network_builder.h
*/

#pragma once

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Creature;

struct NetworkBuilderSettings
{
    int mHiddenNeurons = -1; ///< negative: one per spring
    bool mLengthMotors = true;
    bool mTouchSensors = false; ///< at the end of each segment, for creatures on a ground

    /// How far motors can change their springs at the beginning: components of the direction, angles in radians
    /// (for angled springs), and length relative to the rest length. Evolution can change all of them.
    float mDirectionRange = 0.6f;
    float mAngleRange = 0.6f;
    float mTwistRange = 0.0f; ///< 0: evolution adds the twist where it helps, which worked better than starting with it
    float mLengthRange = 0.05f;

    std::vector<std::string> mInputNeurons; ///< such as those of a skeleton
};

/// Creates a neural network for a body that has none yet, as a starting point for the evolution.
///
/// Every spring gets a direction sensor, a direction motor and a length motor. Angled springs get an angle sensor
/// and an angle motor instead of those for the direction. All sensors are connected to
/// all hidden neurons, and these are connected to each other and to all motors. At first, the connections have
/// no effect (their scale is zero).
class NetworkBuilder
{
public:
    /// Replaces the network that the creature has.
    static void build(const Creature& pCreature, const NetworkBuilderSettings& pSettings = NetworkBuilderSettings());
};

} // namespace pl

} // namespace dab
