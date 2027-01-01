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

    /// How far motors can change their springs at the beginning: components of the direction, and length
    /// relative to the rest length. Evolution can change both.
    float mDirectionRange = 0.6f;
    float mLengthRange = 0.05f;

    std::vector<std::string> mInputNeurons; ///< such as those of a skeleton
};

/// Creates a neural network for a body that has none yet, as a starting point for the evolution.
///
/// Every spring gets a direction sensor, a direction motor and a length motor. All sensors are connected to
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
