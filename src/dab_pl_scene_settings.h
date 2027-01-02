/** \file dab_pl_scene_settings.h
*/

#pragma once

#include "dab_pl_serialize_data.h"
#include "dab_pl_sim_boundary.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// The settings file of a scene, such as "data/scenes/rain.json". See docs/scenes.md for the format.
///
/// A state only contains what is different from the settings at the beginning of the file. This class fades between them.
class SceneSettings
{
public:
    /// Values that replace the ones of the simulation file.
    struct Simulation
    {
        float mStepSize = 0.0f;
        float mStepCount = 0.0f; ///< rounded when it is used
        Vectorf<3> mGravity = Vectorf<3>::Zero();
        float mDamping = 0.0f;
        float mViscosityScale = 0.0f;
        float mPropulsionScale = 0.0f;
    };

    /// Creatures from the same file.
    struct Creatures
    {
        std::string mFile; ///< with the data folder
        int mCount = 1;
        Vectorf<2> mMin = Vectorf<2>::Zero(); ///< they start in this area
        Vectorf<2> mMax = Vectorf<2>::Zero();
        int mRandomSeed = 1;
        float mScale = 1.0f;
        float mMotorMinLength = -1.0f; ///< negative: not in the file, as for the next two values
        float mMotorMaxLength = -1.0f;
        float mSpringLengthStiffness = -1.0f;
        std::vector<std::string> mBoundaries;
    };

    struct State
    {
        std::string mName;
        float mFadeTime = 0.0f; ///< in seconds
        Simulation mSimulation;
        std::vector<Boundary> mBoundaries;
    };

    /// Loads the file pName in the folder "scenes", and the simulation file it mentions. Changes nothing in the simulation.
    /// Throws a SerializeException that says which value is missing, unknown, or not valid. In this case, the previous
    /// settings are kept.
    void load(const std::string& pDataFolder, const std::string& pName);
    void deserialize(const std::string& pText, const std::string& pDataFolder);

    const std::vector<Creatures>& creatures() const { return mCreatures; }
    const std::vector<State>& states() const { return mStates; } ///< at least one

    /// Replaces the settings of the simulation and adds the boundaries, as in the first state.
    void build() const;

    /// Numbers change gradually. What is switched on or off is on during the whole fade. Only affects values that are not the
    /// same in all states, so that OSC commands can change the others.
    void applyState(int pFromState, int pToState, float pMix) const;

protected:
    SimulationData mSimulationFile;
    std::vector<Creatures> mCreatures;
    std::vector<State> mStates;
};

} // namespace pl

} // namespace dab
