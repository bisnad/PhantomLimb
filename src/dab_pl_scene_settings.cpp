/** \file dab_pl_scene_settings.cpp
*/

#include "dab_pl_scene_settings.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_scene.h"
#include "dab_pl_scene_snapshot.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cctype>
#include <cmath>

using namespace dab;
using namespace dab::pl;

namespace
{

using Simulation = SceneSettings::Simulation;
using State = SceneSettings::State;
using Segments = SceneSettings::Segments;
using Special = SceneSettings::Special;
using SpecialKey = SceneSettings::SpecialKey;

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

bool hasBoundary(const std::vector<Boundary>& pBoundaries, const std::string& pName)
{
    return std::any_of(pBoundaries.begin(), pBoundaries.end(), [&](const Boundary& pBoundary) { return SceneSettings::matches(pName, pBoundary.name()); });
}

void
readSimulation(const JsonReader& pParent, Simulation& pSimulation, bool pMedium)
{
    if (!pParent.has("Simulation")) return;
    const JsonReader data = pParent.child("Simulation");
    std::vector<std::string> keys = { "SpringStepSize", "SpringStepCount", "Gravity", "Damping", "ViscosityScale", "PropulsionScale", "Drag", "DragRatio" };
    if (pMedium) keys.push_back("Medium");
    data.checkKeys(keys);

    if (data.has("Medium"))
    {
        const std::string medium = data.get<std::string>("Medium");
        if (medium != "Original" && medium != "Physical") data.child("Medium").fail("must be Original or Physical");
        pSimulation.mPhysicalMedium = medium == "Physical";
    }
    pSimulation.mDrag = readNumber(data, "Drag", pSimulation.mDrag, 0.0f);
    pSimulation.mDragRatio = readNumber(data, "DragRatio", pSimulation.mDragRatio, 0.0f);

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
        data.checkKeys({ "Name", "Area", "Depth", "Active", "OuterBoundary", "CollisionActive", "RepulsionActive", "WrapActive", "RepulsionDistance", "RepulsionAmount", "Friction" });

        for (const std::string& name : data.oneOrMore<std::string>("Name"))
        {
            if (!hasBoundary(pBoundaries, name))
            {
                if (!pAdd || name.find('*') != std::string::npos) data.child("Name").fail("is not a boundary of this scene: " + name);
                data.child("Area"); // must exist
                pBoundaries.push_back(Boundary(name, {}));
            }
            for (Boundary& boundary : pBoundaries)
            {
                if (!SceneSettings::matches(name, boundary.name())) continue;

                if (data.has("Area"))
                {
                    const std::array<Vectorf<2>, 2> area = readArea(data);
                    boundary.setVertices({ area[0], Vectorf<2>(area[1].x(), area[0].y()), area[1], Vectorf<2>(area[0].x(), area[1].y()) });
                }
                if (data.has("Depth"))
                {
                    const Vectorf<2> depth = data.vector<2>("Depth");
                    boundary.setDepth(depth[0], depth[1]);
                }
                boundary.setActive(data.get<bool>("Active", boundary.active()));
                boundary.setOuterBoundary(data.get<bool>("OuterBoundary", boundary.outerBoundary()));
                boundary.setCollisionActive(data.get<bool>("CollisionActive", boundary.collisionActive()));
                boundary.setRepulsionActive(data.get<bool>("RepulsionActive", boundary.repulsionActive()));
                boundary.setWrapActive(data.get<bool>("WrapActive", boundary.wrapActive()));
                boundary.setRepulsionDistance(readNumber(data, "RepulsionDistance", boundary.repulsionDistance(), 0.0f));
                boundary.setRepulsionAmount(readNumber(data, "RepulsionAmount", boundary.repulsionAmount(), 0.0f));
                boundary.setFriction(readNumber(data, "Friction", boundary.friction(), 0.0f));
            }
        }
    }
}

SceneSettings::Creatures
readCreatures(const JsonReader& pData, const std::string& pConfigFolder)
{
    pData.checkKeys({ "File", "Count", "Scale", "Direction", "Position", "Line", "Area", "RandomSeed" });

    SceneSettings::Creatures creatures;
    creatures.mFile = pConfigFolder + "/" + pData.get<std::string>("File");
    creatures.mCount = pData.get<int>("Count", creatures.mCount);
    if (creatures.mCount < 1) pData.child("Count").fail("is too small");
    creatures.mScale = readNumber(pData, "Scale", creatures.mScale, 0.000001f);
    if (pData.has("Direction")) creatures.mDirection = pData.vector<3>("Direction").normalized(); // stays zero

    if (pData.has("Position") + pData.has("Line") + pData.has("Area") > 1) pData.fail("must contain only one of Position, Line and Area");
    if (pData.has("Position")) creatures.mStart = creatures.mEnd = pData.vector<2>("Position");
    if (pData.has("Line"))
    {
        const Vectorf<4> line = pData.vector<4>("Line");
        creatures.mStart = Vectorf<2>(line[0], line[1]);
        creatures.mEnd = Vectorf<2>(line[2], line[3]);
    }
    if (pData.has("Area"))
    {
        const std::array<Vectorf<2>, 2> area = readArea(pData);
        creatures.mStart = area[0];
        creatures.mEnd = area[1];
        creatures.mRandom = true;
        creatures.mRandomSeed = pData.get<int>("RandomSeed", creatures.mRandomSeed);
    }

    return creatures;
}

void
readSegments(const JsonReader& pParent, State& pState, bool pBoundaries)
{
    if (!pParent.has("Segments")) return;
    const std::array<const char*, Segments::ValueCount> names = { "SpringLength", "SpringLengthStiffness", "SpringDirStiffness", "SpringDamping", "PointMass", "MotorMinLength", "MotorMaxLength", "Alpha" };
    std::vector<std::string> keys(names.begin(), names.end());
    keys.push_back("Name");
    if (pBoundaries) keys.push_back("Boundaries");

    for (const JsonReader& data : pParent.children("Segments"))
    {
        data.checkKeys(keys);
        Segments segments;
        segments.mNames = data.oneOrMore<std::string>("Name");
        for (int value = 0; value < Segments::ValueCount; ++value) segments.mValues[value] = readNumber(data, names[value], -1.0f, 0.0f);

        segments.mHasBoundaries = data.has("Boundaries");
        if (segments.mHasBoundaries) segments.mBoundaries = data.list<std::string>("Boundaries");
        for (const std::string& name : segments.mBoundaries)
        {
            const bool exists = std::any_of(pState.mBoundaries.begin(), pState.mBoundaries.end(), [&](const Boundary& pBoundary) { return pBoundary.name() == name; });
            if (!exists) data.child("Boundaries").fail("contains a boundary that is not in this scene: " + name);
        }
        pState.mSegments.push_back(segments);
    }
}

void
readSpecials(const JsonReader& pParent, std::map<std::string, Special>& pSpecials, const std::vector<SpecialKey>& pKeys, bool pComplete)
{
    std::vector<std::string> names;
    for (const SpecialKey& key : pKeys) names.push_back(key.mName);
    if (!pParent.has("Special"))
    {
        if (pComplete && !pKeys.empty()) pParent.child("Special");
        return;
    }
    const JsonReader data = pParent.child("Special");
    data.checkKeys(names);

    for (const SpecialKey& key : pKeys)
    {
        if (!data.has(key.mName))
        {
            if (pComplete) data.child(key.mName); // must exist
            continue;
        }

        Special special;
        if (key.mType == SpecialKey::Type::Number) special.mNumbers = data.oneOrMore<float>(key.mName);
        else if (key.mType == SpecialKey::Type::Switch) special.mNumbers = { data.get<bool>(key.mName) ? 1.0f : 0.0f };
        else special.mTexts = data.oneOrMore<std::string>(key.mName);

        const int count = static_cast<int>(special.mNumbers.size() + special.mTexts.size());
        if (key.mCount >= 0 && count != key.mCount) data.child(key.mName).fail("must have " + std::to_string(key.mCount) + (key.mCount == 1 ? " value" : " values"));
        pSpecials[key.mName] = special;
    }
}

SceneSettings::Header
readHeader(const JsonReader& pData)
{
    SceneSettings::Header header;
    header.mName = pData.get<std::string>("Name");
    if (header.mName.empty()) pData.child("Name").fail("must not be empty");
    header.mType = pData.get<std::string>("Type");
    return header;
}

/// For a state that consists of a snapshot.
bool
isSnapshot(const JsonReader& pData)
{
    return pData.has("CreaturesFile") || pData.has("SimulationFile") || pData.has("VisualizationFile");
}

std::shared_ptr<const SceneSnapshot>
readSnapshot(const JsonReader& pData, const std::string& pConfigFolder)
{
    pData.checkKeys({ "Name", "FadeTime", "CreaturesFile", "SimulationFile", "VisualizationFile", "CreatureSources" });
    SceneSnapshot::Files files;
    files.mCreatures = pData.get<std::string>("CreaturesFile");
    files.mSimulation = pData.get<std::string>("SimulationFile");
    files.mVisualization = pData.get<std::string>("VisualizationFile");
    SceneSnapshot snapshot = SceneSnapshot::load(pConfigFolder, files);
    if (pData.has("CreatureSources")) snapshot.mCreatureSources = pData.list<std::string>("CreatureSources");
    return std::make_shared<const SceneSnapshot>(std::move(snapshot));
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
    pSet(from + (to - from) * pMix);
}

/// The same for something that can be on or off.
template<typename Get, typename Set>
void
change(const std::vector<State>& pStates, int pFrom, int pTo, float pMix, const Get& pGet, const Set& pSet)
{
    const bool first = pGet(pStates[0]);
    if (std::all_of(pStates.begin(), pStates.end(), [&](const State& pState) { return pGet(pState) == first; })) return;

    pSet(pGet(pStates[pTo]) && (pMix >= 1.0f || pGet(pStates[pFrom])));
}

} // namespace

SceneSettings::Header
SceneSettings::loadHeader(const std::string& pConfigFolder, const std::string& pName)
{
    const std::string name = "scenes/" + pName;
    const std::string text = SerializeTools::load(pConfigFolder + "/" + name);
    try
    {
        const nlohmann::json json = JsonReader::parse(text);
        return readHeader(JsonReader(json, ""));
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(name + ": " + exception.what());
    }
}

bool
SceneSettings::sameName(const std::string& pName1, const std::string& pName2)
{
    const auto simple = [](char c) { return c == '_' ? ' ' : static_cast<char>(std::tolower(static_cast<unsigned char>(c))); };
    return pName1.size() == pName2.size() && std::equal(pName1.begin(), pName1.end(), pName2.begin(), [&](char a, char b) { return simple(a) == simple(b); });
}

void
SceneSettings::load(const std::string& pConfigFolder, const std::string& pName, const std::vector<SpecialKey>& pSpecialKeys)
{
    const std::string name = "scenes/" + pName;
    const std::string text = SerializeTools::load(pConfigFolder + "/" + name);
    try
    {
        deserialize(text, pConfigFolder, pSpecialKeys);
    }
    catch (const SerializeException& exception)
    {
        throw SerializeException(name + ": " + exception.what());
    }
}

void
SceneSettings::deserialize(const std::string& pText, const std::string& pConfigFolder, const std::vector<SpecialKey>& pSpecialKeys)
{
    const nlohmann::json json = JsonReader::parse(pText);
    const JsonReader data(json, "");
    data.checkKeys({ "Name", "Type", "View", "SimulationFile", "Simulation", "OutlinesAreObstacles", "Boundaries", "Creatures", "CreatureSettings", "Segments", "Special", "States" });

    SceneSettings result;
    result.mHeader = readHeader(data);
    const bool custom = sameName(result.mHeader.mType, "custom"); // only consists of snapshots
    if (custom) data.checkKeys({ "Name", "Type", "View", "States" });
    else result.mSimulationFile = SerializeFormat::readSimulation(SerializeTools::load(pConfigFolder + "/" + data.get<std::string>("SimulationFile")));
    const SimulationData& file = result.mSimulationFile;

    State start;
    start.mSimulation.mStepSize = file.mStepSize;
    start.mSimulation.mStepCount = static_cast<float>(file.mStepCount);
    start.mSimulation.mGravity = file.mGravity;
    start.mSimulation.mDamping = file.mDamping;
    start.mSimulation.mViscosityScale = file.mViscosityScale;
    start.mSimulation.mPropulsionScale = file.mPropulsionScale;
    start.mSimulation.mPhysicalMedium = file.mPhysicalMedium;
    start.mSimulation.mDrag = file.mDrag;
    start.mSimulation.mDragRatio = file.mDragRatio;
    readSimulation(data, start.mSimulation, true);

    if (data.has("View"))
    {
        const JsonReader view = data.child("View");
        view.checkKeys({ "Position", "Target", "Up", "FieldOfView", "Follow" });
        result.mHasView = true;
        result.mView.mPosition = view.vector<3>("Position");
        result.mView.mTarget = view.vector<3>("Target");
        if (result.mView.mPosition == result.mView.mTarget) view.child("Target").fail("must not be the same as Position");
        if (view.has("Up")) result.mView.mUp = view.vector<3>("Up");
        if ((result.mView.mTarget - result.mView.mPosition).cross(result.mView.mUp).norm() < 1e-6f) view.fail("is not possible, because the camera looks in the direction of Up");
        result.mView.mFieldOfView = readNumber(view, "FieldOfView", result.mView.mFieldOfView, 1.0f);
        if (result.mView.mFieldOfView > 170.0f) view.child("FieldOfView").fail("is too large");
        result.mView.mFollow = view.get<std::string>("Follow", "");
    }

    if (!custom) start.mBoundaries = Scene::trackBoundaries(data.get<bool>("OutlinesAreObstacles", true));
    readBoundaries(data, start.mBoundaries, true);

    readSegments(data, start, true);
    readSpecials(data, start.mSpecials, pSpecialKeys, true);

    if (!custom) for (const JsonReader& creatures : data.children("Creatures")) result.mCreatures.push_back(readCreatures(creatures, pConfigFolder));
    if (data.has("CreatureSettings"))
    {
        const JsonReader files = data.child("CreatureSettings");
        for (const std::string& name : files.keys()) result.mCreatureSettings[name] = pConfigFolder + "/" + files.get<std::string>(name);
    }

    for (const JsonReader& stateData : data.children("States"))
    {
        const bool snapshot = isSnapshot(stateData);
        if (!snapshot && custom) stateData.child("CreaturesFile"); // must exist
        if (snapshot && !custom && result.mStates.empty()) stateData.fail("must not contain files, because it is the beginning of the scene");
        if (!snapshot) stateData.checkKeys({ "Name", "FadeTime", "LineWidth", "CreatureSettings", "Simulation", "Boundaries", "Segments", "Special" });
        State state = start;
        state.mName = stateData.get<std::string>("Name");
        for (const State& other : result.mStates)
        {
            if (sameName(other.mName, state.mName)) stateData.child("Name").fail("is the same as that of another state: " + state.mName);
        }
        state.mFadeTime = readNumber(stateData, "FadeTime", 0.0f, 0.0f);
        if (snapshot)
        {
            state.mSnapshot = readSnapshot(stateData, pConfigFolder);
            result.mStates.push_back(state);
            continue;
        }
        state.mLineWidth = readNumber(stateData, "LineWidth", state.mLineWidth, 0.0f);
        state.mCreatureSettings = stateData.get<std::string>("CreatureSettings", state.mCreatureSettings);
        if (stateData.has("CreatureSettings") && state.mCreatureSettings != "settings0" && result.mCreatureSettings.count(state.mCreatureSettings) == 0)
        {
            stateData.child("CreatureSettings").fail("is not in the list at the beginning of the file: " + state.mCreatureSettings);
        }
        readSimulation(stateData, state.mSimulation, false);
        readBoundaries(stateData, state.mBoundaries, false);
        readSegments(stateData, state, false);
        readSpecials(stateData, state.mSpecials, pSpecialKeys, false);
        result.mStates.push_back(state);
    }
    if (result.mStates.empty()) data.child("States").fail("must contain at least one state");

    *this = result;
}

void
SceneSettings::build() const
{
    if (mStates[0].mSnapshot != nullptr)
    {
        SerializeTools::get().restoreSimulation(mStates[0].mSnapshot->mSimulation);
        return;
    }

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
    springs.setMedium(state.mSimulation.mPhysicalMedium ? Medium::Physical : Medium::Original);
    springs.setDrag(state.mSimulation.mDrag);
    springs.setDragRatio(state.mSimulation.mDragRatio);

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
    number([](const State& s) { return s.mSimulation.mDrag; }, [&](float v) { springs.setDrag(v); });
    number([](const State& s) { return s.mSimulation.mDragRatio; }, [&](float v) { springs.setDragRatio(v); });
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
        onOff([index](const State& s) { return s.mBoundaries[index].outerBoundary(); }, [&](bool v) { boundary->setOuterBoundary(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].collisionActive(); }, [&](bool v) { boundary->setCollisionActive(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].repulsionActive(); }, [&](bool v) { boundary->setRepulsionActive(v); });
        onOff([index](const State& s) { return s.mBoundaries[index].wrapActive(); }, [&](bool v) { boundary->setWrapActive(v); });
        number([index](const State& s) { return s.mBoundaries[index].repulsionDistance(); }, [&](float v) { boundary->setRepulsionDistance(v); });
        number([index](const State& s) { return s.mBoundaries[index].repulsionAmount(); }, [&](float v) { boundary->setRepulsionAmount(v); });
        number([index](const State& s) { return s.mBoundaries[index].friction(); }, [&](float v) { boundary->setFriction(v); });

        const auto vertices = [&](int pState) -> const std::vector<Vectorf<2>>& { return mStates[pState].mBoundaries[index].vertices(); };
        bool moves = false;
        for (size_t state = 1; state < mStates.size(); ++state) moves = moves || vertices(static_cast<int>(state)) != vertices(0);
        if (!moves || vertices(pFromState).size() != vertices(pToState).size()) continue;
        std::vector<Vectorf<2>> mixed;
        for (size_t i = 0; i < vertices(pToState).size(); ++i) mixed.push_back(vertices(pFromState)[i] + (vertices(pToState)[i] - vertices(pFromState)[i]) * pMix);
        boundary->setVertices(mixed);
    }
}

float
SceneSettings::segmentValue(const std::string& pSegment, Segments::Value pValue, int pState) const
{
    std::vector<std::array<float, Segments::ValueCount>>& values = mSegmentValues[pSegment];
    if (values.empty())
    {
        for (const State& state : mStates)
        {
            std::array<float, Segments::ValueCount> result;
            result.fill(-1.0f);
            for (const Segments& segments : state.mSegments)
            {
                const auto fits = [&](const std::string& pName) { return matches(pName, pSegment); };
                if (std::none_of(segments.mNames.begin(), segments.mNames.end(), fits)) continue;
                for (int value = 0; value < Segments::ValueCount; ++value)
                {
                    if (segments.mValues[value] >= 0.0f) result[value] = segments.mValues[value];
                }
            }
            values.push_back(result);
        }
    }

    return values[pState][pValue];
}

std::vector<std::string>
SceneSettings::segmentBoundaries(const std::string& pSegment) const
{
    const std::vector<Segments>& list = mStates[0].mSegments;
    for (auto segments = list.rbegin(); segments != list.rend(); ++segments)
    {
        if (!segments->mHasBoundaries) continue;
        for (const std::string& name : segments->mNames)
        {
            if (matches(name, pSegment)) return segments->mBoundaries;
        }
    }

    return {};
}

void
SceneSettings::applySegments(int pFromState, int pToState, float pMix, bool pAll) const
{
    for (BodySegment* segment : BodySimulation::get().bodySegments())
    {
        for (int index = 0; index < Segments::ValueCount; ++index)
        {
            const Segments::Value key = static_cast<Segments::Value>(index);
            const float to = segmentValue(segment->name(), key, pToState);
            if (to < 0.0f || key == Segments::Alpha) continue; // the app draws the segments
            const float from = segmentValue(segment->name(), key, pFromState);
            if (from < 0.0f && pMix < 1.0f) continue;

            bool changes = pAll;
            for (size_t state = 1; state < mStates.size() && !changes; ++state) changes = segmentValue(segment->name(), key, static_cast<int>(state)) != segmentValue(segment->name(), key, 0);
            if (!changes) continue;

            const float value = from < 0.0f ? to : from + (to - from) * pMix;
            if (key == Segments::Length) segment->setSpringLength(-1, value);
            else if (key == Segments::LengthStiffness) segment->setSpringLengthStiffness(-1, value);
            else if (key == Segments::DirStiffness) segment->setSpringDirStiffness(-1, value);
            else if (key == Segments::Damping) segment->setSpringDamping(-1, value);
            else if (key == Segments::PointMass) segment->setPointMass(-1, value);
            for (MotorNeuron* motor : segment->motorNeurons())
            {
                LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motor);
                if (lengthMotor != nullptr && key == Segments::MotorMinLength) lengthMotor->setMinLength(value);
                if (lengthMotor != nullptr && key == Segments::MotorMaxLength) lengthMotor->setMaxLength(value);
            }
        }
    }
}

bool
SceneSettings::matches(const std::string& pPattern, const std::string& pName)
{
    size_t pattern = 0, name = 0, star = std::string::npos, starName = 0;
    while (name < pName.size())
    {
        if (pattern < pPattern.size() && pPattern[pattern] == '*')
        {
            star = pattern++;
            starName = name;
        }
        else if (pattern < pPattern.size() && pPattern[pattern] == pName[name])
        {
            ++pattern;
            ++name;
        }
        else if (star != std::string::npos) // the star stands for one more character
        {
            pattern = star + 1;
            name = ++starName;
        }
        else return false;
    }
    while (pattern < pPattern.size() && pPattern[pattern] == '*') ++pattern;

    return pattern == pPattern.size();
}
