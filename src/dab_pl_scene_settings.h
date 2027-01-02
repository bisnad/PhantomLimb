/** \file dab_pl_scene_settings.h
*/

#pragma once

#include "dab_pl_serialize_data.h"
#include "dab_pl_sim_boundary.h"

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

struct SceneSnapshot;

/// The settings file of a scene, such as "configs/scenes/rain.json". See docs/scenes.md for the format.
///
/// A state only contains what is different from the settings at the beginning of the file. This class fades between them.
/// States that were saved while the app was running consist of a snapshot instead, see SnapshotFade.
///
/// Names of boundaries and body segments can contain "*" for any text, and then belong to several of them.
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
        bool mPhysicalMedium = false; ///< the same in all states
        float mDrag = 0.0f; ///< this and the next one: only for the physical medium
        float mDragRatio = 0.0f;
    };

    /// A camera, for scenes that don't show the flat stage.
    struct View
    {
        Vectorf<3> mPosition = Vectorf<3>::Zero();
        Vectorf<3> mTarget = Vectorf<3>::Zero();
        Vectorf<3> mUp = Vectorf<3>::UnitY(); ///< this direction is at the top
        float mFieldOfView = 60.0f; ///< in degrees
        std::string mFollow; ///< a body segment whose creature the camera follows. Empty: none
    };

    /// Creatures from the same file.
    struct Creatures
    {
        std::string mFile; ///< with the data folder
        int mCount = 1;
        float mScale = 1.0f;
        Vectorf<3> mDirection = Vectorf<3>::UnitX(); ///< zero: as in the file
        Vectorf<2> mStart = Vectorf<2>::Zero(); ///< they are on a line from here to mEnd, or anywhere in this area
        Vectorf<2> mEnd = Vectorf<2>::Zero();
        bool mRandom = false;
        int mRandomSeed = 1;
    };

    /// For all body segments with matching names.
    struct Segments
    {
        enum Value { Length, LengthStiffness, DirStiffness, Damping, PointMass, MotorMinLength, MotorMaxLength, Alpha, ValueCount };

        Segments() { mValues.fill(-1.0f); }

        std::vector<std::string> mNames;
        std::array<float, ValueCount> mValues; ///< negative: not in the file
        bool mHasBoundaries = false;
        std::vector<std::string> mBoundaries;
    };

    /// A value that only one scene knows.
    struct Special
    {
        std::vector<float> mNumbers; ///< something that can be on or off is 1 or 0
        std::vector<std::string> mTexts;
    };

    /// Each special value must be in the upper part of the file. States can replace it.
    struct SpecialKey
    {
        enum class Type { Number, Switch, Text };

        std::string mName;
        Type mType = Type::Number;
        int mCount = 1; ///< negative: any number of values
    };

    struct State
    {
        std::string mName;
        float mFadeTime = 0.0f; ///< in seconds
        float mLineWidth = 1.0f;
        std::string mCreatureSettings = "settings0";
        Simulation mSimulation;
        std::vector<Boundary> mBoundaries; ///< the same ones in all states
        std::vector<Segments> mSegments; ///< the last one that contains a value counts
        std::map<std::string, Special> mSpecials;
        std::shared_ptr<const SceneSnapshot> mSnapshot; ///< nullptr, or everything in this state. Then, the other values are those of the beginning
    };

    /// Loads the file pName in the folder "scenes", and the simulation file it mentions. Changes nothing in the simulation.
    /// Throws a SerializeException that says which value is missing, unknown, or not valid. In this case, the previous
    /// settings are kept.
    void load(const std::string& pConfigFolder, const std::string& pName, const std::vector<SpecialKey>& pSpecialKeys = {});
    void deserialize(const std::string& pText, const std::string& pConfigFolder, const std::vector<SpecialKey>& pSpecialKeys = {});

    /// The beginning of a settings file.
    struct Header
    {
        std::string mName; ///< selects the scene
        std::string mType; ///< the class with its behavior, see Scene::type()
    };

    /// Throws a SerializeException if the file is missing, or has no name or type. Ignores all other mistakes.
    static Header loadHeader(const std::string& pConfigFolder, const std::string& pName);

    /// Upper and lower case make no difference, and "_" is the same as a space. So names don't need quotation marks in Max.
    static bool sameName(const std::string& pName1, const std::string& pName2);

    const std::string& name() const { return mHeader.mName; } ///< empty before loading
    const std::vector<Creatures>& creatures() const { return mCreatures; }
    const std::vector<State>& states() const { return mStates; } ///< at least one after loading

    /// nullptr if the scene shows the stage.
    const View* view() const { return mHasView ? &mView : nullptr; }

    /// Files of settings for creatures, with the data folder, see CreatureSettingsManager.
    const std::map<std::string, std::string>& creatureSettings() const { return mCreatureSettings; }

    // special values

    float number(const std::string& pKey, int pState = 0) const { return special(pKey, pState).mNumbers[0]; }
    const std::vector<float>& numbers(const std::string& pKey, int pState = 0) const { return special(pKey, pState).mNumbers; }
    bool on(const std::string& pKey, int pState = 0) const { return number(pKey, pState) != 0.0f; }
    const std::vector<std::string>& texts(const std::string& pKey, int pState = 0) const { return special(pKey, pState).mTexts; }

    // body segments

    /// Negative if the file doesn't contain the value.
    float segmentValue(const std::string& pSegment, Segments::Value pValue, int pState) const;
    /// Boundaries that affect the segment in the beginning.
    std::vector<std::string> segmentBoundaries(const std::string& pSegment) const;

    /// Replaces the settings of the simulation and adds the boundaries, as in the first state. If this is a snapshot, also
    /// adds its creatures.
    void build() const;

    /// Simulation and boundaries. Numbers change gradually. As in the original software, something is switched on at the end of
    /// the fade, and switched off at the beginning. Only affects values that are not the same in all states, so that OSC
    /// commands can change the others.
    void applyState(int pFromState, int pToState, float pMix) const;

    /// The same for existing body segments. Values that are missing in the previous state are set at the end of the fade.
    /// pAll: also sets values that are the same in all states.
    void applySegments(int pFromState, int pToState, float pMix, bool pAll = false) const;

    /// Checks if a name fits to a text with "*".
    static bool matches(const std::string& pPattern, const std::string& pName);

protected:
    Header mHeader;
    SimulationData mSimulationFile;
    bool mHasView = false;
    View mView;
    std::vector<Creatures> mCreatures;
    std::map<std::string, std::string> mCreatureSettings;
    std::vector<State> mStates;
    mutable std::map<std::string, std::vector<std::array<float, Segments::ValueCount>>> mSegmentValues; ///< of each state, for the segments that were used already

    const Special& special(const std::string& pKey, int pState) const { return mStates[pState].mSpecials.at(pKey); }
};

} // namespace pl

} // namespace dab
