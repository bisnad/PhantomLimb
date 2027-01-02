/** \file dab_pl_scene_settings.cpp
*/

#include "dab_pl_scene_settings.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_scene.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

using Simulation = SceneSettings::Simulation;
using State = SceneSettings::State;

float
readNumber(const JsonReader& pData, const std::string& pKey, float pDefault, float pMin)
{
    const float value = pData.get<float>(pKey, pDefault);
    if (pData.has(pKey) && value < pMin) pData.child(pKey).fail("is too small");
    return value;
}

/// The corners with the smallest and the largest coordinates.
std::array<Vectorf<2>, 2>
readArea(const JsonReader& pData)
{
    const Vectorf<4> area = pData.vector<4>("Area");
    if (area[0] >= area[2] || area[1] >= area[3]) pData.child("Area").fail("must contain the smaller x and y, and then the larger ones");
    return { Vectorf<2>(area[0], area[1]), Vectorf<2>(area[2], area[3]) };
}

void
readSimulation(const JsonReader& pParent, Simulation& pSimulation)
{
    if (!pParent.has("Simulation")) return;
    const JsonReader data = pParent.child("Simulation");
    data.checkKeys({ "SpringStepSize", "SpringStepCount", "Gravity", "Damping", "ViscosityScale", "PropulsionScale" });

    pSimulation.mStepSize = readNumber(data, "SpringStepSize", pSimulation.mStepSize, 0.0f);
    pSimulation.mStepCount = readNumber(data, "SpringStepCount", pSimulation.mStepCount, 1.0f);
    if (data.has("Gravity")) pSimulation.mGravity = data.vector<3>("Gravity");
    pSimulation.mDamping = readNumber(data, "Damping", pSimulation.mDamping, 0.0f);
    pSimulation.mViscosityScale = readNumber(data, "ViscosityScale", pSimulation.mViscosityScale, 0.0f);
    pSimulation.mPropulsionScale = readNumber(data, "PropulsionScale", pSimulation.mPropulsionScale, 0.0f);
}

/// Changes boundaries that exist already. Only adds new ones if pAdd is true.
void
readBoundaries(const JsonReader& pParent, std::vector<Boundary>& pBoundaries, bool pAdd)
{
    if (!pParent.has("Boundaries")) return;
    for (const JsonReader& data : pParent.children("Boundaries"))
    {
        std::vector<std::string> keys = { "Name", "Active", "CollisionActive", "RepulsionActive", "WrapActive", "RepulsionDistance", "RepulsionAmount" };
        if (pAdd) keys.push_back("Area");
        data.checkKeys(keys);

        const std::string name = data.get<std::string>("Name");
        auto boundary = std::find_if(pBoundaries.begin(), pBoundaries.end(), [&](const Boundary& pBoundary) { return pBoundary.name() == name; });
        if (boundary == pBoundaries.end())
        {
            if (!pAdd) data.child("Name").fail("is not a boundary of this scene: " + name);
            pBoundaries.push_back(Boundary(name, {}));
            boundary = pBoundaries.end() - 1;
            data.child("Area"); // must exist
        }

        if (data.has("Area"))
        {
            const std::array<Vectorf<2>, 2> area = readArea(data);
            boundary->setVertices({ area[0], Vectorf<2>(area[1].x(), area[0].y()), area[1], Vectorf<2>(area[0].x(), area[1].y()) });
        }
        boundary->setActive(data.get<bool>("Active", boundary->active()));
        boundary->setCollisionActive(data.get<bool>("CollisionActive", boundary->collisionActive()));
        boundary->setRepulsionActive(data.get<bool>("RepulsionActive", boundary->repulsionActive()));
        boundary->setWrapActive(data.get<bool>("WrapActive", boundary->wrapActive()));
        boundary->setRepulsionDistance(readNumber(data, "RepulsionDistance", boundary->repulsionDistance(), 0.0f));
        boundary->setRepulsionAmount(readNumber(data, "RepulsionAmount", boundary->repulsionAmount(), 0.0f));
    }
}

SceneSettings::Creatures
readCreatures(const JsonReader& pData, const std::string& pDataFolder, const std::vector<Boundary>& pBoundaries)
{
    pData.checkKeys({ "File", "Count", "Area", "RandomSeed", "Scale", "MotorMinLength", "MotorMaxLength", "SpringLengthStiffness", "Boundaries" });

    SceneSettings::Creatures creatures;
    creatures.mFile = pDataFolder + "/" + pData.get<std::string>("File");
    creatures.mCount = pData.get<int>("Count", creatures.mCount);
    if (creatures.mCount < 1) pData.child("Count").fail("is too small");
    const std::array<Vectorf<2>, 2> area = readArea(pData);
    creatures.mMin = area[0];
    creatures.mMax = area[1];
    creatures.mRandomSeed = pData.get<int>("RandomSeed", creatures.mRandomSeed);
    creatures.mScale = readNumber(pData, "Scale", creatures.mScale, 0.00001f);
    creatures.mMotorMinLength = readNumber(pData, "MotorMinLength", creatures.mMotorMinLength, 0.0f);
    creatures.mMotorMaxLength = readNumber(pData, "MotorMaxLength", creatures.mMotorMaxLength, 0.0f);
    creatures.mSpringLengthStiffness = readNumber(pData, "SpringLengthStiffness", creatures.mSpringLengthStiffness, 0.0f);
    if (pData.has("Boundaries")) creatures.mBoundaries = pData.list<std::string>("Boundaries");
    for (const std::string& name : creatures.mBoundaries)
    {
        if (std::none_of(pBoundaries.begin(), pBoundaries.end(), [&](const Boundary& pBoundary) { return pBoundary.name() == name; }))
        {
            pData.child("Boundaries").fail("contains a boundary that is not in this scene: " + name);
        }
    }

    return creatures;
}

/// pGet returns a value of a state, and pSet is called with the value during the fade. Does nothing if all states are equal.
template<typename Get, typename Set>
void
fade(const std::vector<State>& pStates, int pFrom, int pTo, float pMix, const Get& pGet, const Set& pSet)
{
    const float first = pGet(pStates[0]);
    if (std::all_of(pStates.begin(), pStates.end(), [&](const State& pState) { return pGet(pState) == first; })) return;

    const float from = pGet(pStates[pFrom]);
    const float to = pGet(pStates[pTo]);
    pSet(pMix >= 1.0f ? to : from + (to - from) * pMix);
}

/// The same for something that can be on or off.
template<typename Get, typename Set>
void
change(const std::vector<State>& pStates, int pFrom, int pTo, float pMix, const Get& pGet, const Set& pSet)
{
    const bool first = pGet(pStates[0]);
    if (std::all_of(pStates.begin(), pStates.end(), [&](const State& pState) { return pGet(pState) == first; })) return;

    pSet(pGet(pStates[pTo]) || (pMix < 1.0f && pGet(pStates[pFrom])));
}

} // namespace

void
SceneSettings::load(const std::string& pDataFolder, const std::string& pName)
{
    const std::string name = "scenes/" + pName;
    const std::string text = SerializeTools::load(pDataFolder + "/" + name);
    try
    {
        deserialize(text, pDataFolder);
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(name + ": " + exception.what());
    }
}

void
SceneSettings::deserialize(const std::string& pText, const std::string& pDataFolder)
{
    const nlohmann::json json = JsonReader::parse(pText);
    const JsonReader data(json, "");
    data.checkKeys({ "SimulationFile", "Simulation", "OutlinesAreObstacles", "Boundaries", "Creatures", "States" });

    SceneSettings result;
    result.mSimulationFile = SerializeFormat::readSimulation(SerializeTools::load(pDataFolder + "/" + data.get<std::string>("SimulationFile")));
    const SimulationData& file = result.mSimulationFile;

    State start;
    start.mSimulation.mStepSize = file.mStepSize;
    start.mSimulation.mStepCount = static_cast<float>(file.mStepCount);
    start.mSimulation.mGravity = file.mGravity;
    start.mSimulation.mDamping = file.mDamping;
    start.mSimulation.mViscosityScale = file.mViscosityScale;
    start.mSimulation.mPropulsionScale = file.mPropulsionScale;
    readSimulation(data, start.mSimulation);

    start.mBoundaries = Scene::trackBoundaries(data.get<bool>("OutlinesAreObstacles", true));
    readBoundaries(data, start.mBoundaries, true);

    for (const JsonReader& creatures : data.children("Creatures")) result.mCreatures.push_back(readCreatures(creatures, pDataFolder, start.mBoundaries));

    for (const JsonReader& stateData : data.children("States"))
    {
        stateData.checkKeys({ "Name", "FadeTime", "Simulation", "Boundaries" });
        State state = start;
        state.mName = stateData.get<std::string>("Name");
        state.mFadeTime = readNumber(stateData, "FadeTime", 0.0f, 0.0f);
        readSimulation(stateData, state.mSimulation);
        readBoundaries(stateData, state.mBoundaries, false);
        result.mStates.push_back(state);
    }
    if (result.mStates.empty()) data.child("States").fail("must contain at least one state");

    *this = result;
}

void
SceneSettings::build() const
{
    SerializeTools::get().deserializeSimulation(SerializeFormat::write(mSimulationFile));

    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    const State& state = mStates[0];
    simulation.setSpringSimStepSize(state.mSimulation.mStepSize);
    simulation.setSpringSimStepCount(static_cast<int>(std::lround(state.mSimulation.mStepCount)));
    springs.setGravity(state.mSimulation.mGravity);
    springs.setDamping(state.mSimulation.mDamping);
    springs.setViscosityScale(state.mSimulation.mViscosityScale);
    springs.setPropulsionScale(state.mSimulation.mPropulsionScale);

    for (const Boundary& boundary : state.mBoundaries) simulation.addBoundary(boundary);
}

void
SceneSettings::applyState(int pFromState, int pToState, float pMix) const
{
    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();

    const auto number = [&](const auto& pGet, const auto& pSet) { fade(mStates, pFromState, pToState, pMix, pGet, pSet); };
    const auto onOff = [&](const auto& pGet, const auto& pSet) { change(mStates, pFromState, pToState, pMix, pGet, pSet); };

    number([](const State& s) { return s.mSimulation.mStepSize; }, [&](float v) { simulation.setSpringSimStepSize(v); });
    number([](const State& s) { return s.mSimulation.mStepCount; }, [&](float v) { simulation.setSpringSimStepCount(static_cast<int>(std::lround(v))); });
    number([](const State& s) { return s.mSimulation.mDamping; }, [&](float v) { springs.setDamping(v); });
    number([](const State& s) { return s.mSimulation.mViscosityScale; }, [&](float v) { springs.setViscosityScale(v); });
    number([](const State& s) { return s.mSimulation.mPropulsionScale; }, [&](float v) { springs.setPropulsionScale(v); });
    for (int axis = 0; axis < 3; ++axis)
    {
        number([axis](const State& s) { return s.mSimulation.mGravity[axis]; }, [&](float v)
        {
            Vectorf<3> gravity = springs.gravity();
            gravity[axis] = v;
            springs.setGravity(gravity);
        });
    }

    for (size_t index = 0; index < mStates[0].mBoundaries.size(); ++index) // the same ones in all states
    {
        Boundary* boundary = simulation.boundary(mStates[0].mBoundaries[index].name());
        if (boundary == nullptr) continue; // removed with an OSC command

        onOff([index](const State& s) { return s.mBoundaries[index].active(); }, [&](bool v) { boundary->setActive(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].collisionActive(); }, [&](bool v) { boundary->setCollisionActive(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].repulsionActive(); }, [&](bool v) { boundary->setRepulsionActive(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].wrapActive(); }, [&](bool v) { boundary->setWrapActive(v); });
        number([index](const State& s) { return s.mBoundaries[index].repulsionDistance(); }, [&](float v) { boundary->setRepulsionDistance(v); });
        number([index](const State& s) { return s.mBoundaries[index].repulsionAmount(); }, [&](float v) { boundary->setRepulsionAmount(v); });
    }
}
