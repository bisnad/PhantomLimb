/** \file dab_pl_control_listener.cpp
*/

#include "dab_pl_control_listener.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_tracker.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <regex>
#include <set>

using namespace dab;
using namespace dab::pl;

namespace
{

const std::string sPatternPrefix = "_reg_";

bool isPattern(const std::string& pName) { return pName.compare(0, sPatternPrefix.size(), sPatternPrefix) == 0; }

/// Throws std::regex_error if the pattern is not valid.
std::regex pattern(const std::string& pName) { return std::regex(pName.substr(sPatternPrefix.size())); }

template<typename Type>
Type*
byName(const std::vector<Type*>& pObjects, const std::string& pName, const std::string& pKind)
{
    for (Type* object : pObjects)
    {
        if (object->name() == pName) return object;
    }

    throw OscException("there is no " + pKind + " '" + pName + "'");
}

/// The objects that an argument of type t selects. Only a pattern can select nothing.
template<typename Type>
std::vector<Type*>
select(const std::vector<Type*>& pObjects, const OscArguments& pArguments, size_t pIndex, const std::string& pKind)
{
    if (!pArguments.isText(pIndex))
    {
        const int index = pArguments.integer(pIndex);
        if (index < 0) return pObjects;
        if (index >= static_cast<int>(pObjects.size())) throw OscException("there is no " + pKind + " " + std::to_string(index));
        return { pObjects[index] };
    }

    const std::string& name = pArguments.text(pIndex);
    if (!isPattern(name)) return { byName(pObjects, name, pKind) };

    std::vector<Type*> result;
    const std::regex expression = pattern(name);
    for (Type* object : pObjects)
    {
        if (std::regex_search(object->name(), expression)) result.push_back(object);
    }
    return result;
}

template<typename Type>
void
requireNew(const std::vector<Type*>& pObjects, const std::string& pName, const std::string& pKind)
{
    for (const Type* object : pObjects)
    {
        if (object->name() == pName) throw OscException("there is a " + pKind + " '" + pName + "' already");
    }
}

template<typename Type>
void
remove(const std::vector<Type*>& pSelected)
{
    for (Type* object : pSelected) delete object;
}

std::vector<BodySegment*>
segments(const OscArguments& pArguments, size_t pIndex)
{
    return select(BodySimulation::get().bodySegments(), pArguments, pIndex, "body segment");
}

/// The names of the two classes.
SpringType
springType(const std::string& pName)
{
    if (pName == "DirSpring") return SpringType::Directed;
    if (pName == "AngleSpring") return SpringType::Angled;
    throw OscException("unknown spring type '" + pName + "', expected DirSpring or AngleSpring");
}

std::vector<Neuron*>
neurons(const OscArguments& pArguments, size_t pIndex)
{
    return select(NeuralSimulation::get().neurons(), pArguments, pIndex, "neuron");
}

std::vector<Boundary*>
boundaries(const OscArguments& pArguments, size_t pIndex)
{
    return select(BodySimulation::get().boundaries(), pArguments, pIndex, "boundary");
}

/// Calls the function for each combination of two objects.
template<typename Type, typename Function>
void
forPairs(const std::vector<Type*>& pObjects1, const std::vector<Type*>& pObjects2, Function pFunction)
{
    for (Type* object1 : pObjects1)
    {
        for (Type* object2 : pObjects2)
        {
            pFunction(object1, object2);
        }
    }
}

void
requireImmediate(float pDuration)
{
    if (pDuration > 0.0f) throw OscException("gradual changes are not supported yet. Use the duration 0");
}

int
requireRange(int pValue, int pMin, int pMax, const std::string& pName)
{
    if (pValue < pMin || pValue > pMax) throw OscException(pName + " must be between " + std::to_string(pMin) + " and " + std::to_string(pMax));
    return pValue;
}

void
requirePoint(const BodySegment& pSegment, int pPointIndex)
{
    if (pPointIndex < 0 || pSegment.massPoint(pPointIndex) == nullptr) throw OscException("body segment '" + pSegment.name() + "' has no mass point " + std::to_string(pPointIndex));
}

/// The mass points of all segments. Those that belong to several segments are only contained once.
std::vector<MassPoint*>
massPoints(const std::vector<BodySegment*>& pSegments)
{
    std::vector<MassPoint*> result;
    for (BodySegment* segment : pSegments)
    {
        for (unsigned int pI = 0; segment->massPoint(pI) != nullptr; ++pI)
        {
            MassPoint* point = segment->massPoint(pI);
            if (std::find(result.begin(), result.end(), point) == result.end()) result.push_back(point);
        }
    }
    return result;
}

Vectorf<3>
center(const std::vector<MassPoint*>& pPoints)
{
    Vectorf<3> sum = Vectorf<3>::Zero();
    for (const MassPoint* point : pPoints) sum += point->position();
    return sum / static_cast<float>(pPoints.size());
}

std::vector<Vectorf<2>>
vertices(const std::vector<float>& pCoordinates)
{
    if (pCoordinates.size() < 6) throw OscException("a boundary needs x and y for at least three points");

    std::vector<Vectorf<2>> result;
    for (size_t cI = 0; cI < pCoordinates.size(); cI += 2) result.push_back(Vectorf<2>(pCoordinates[cI], pCoordinates[cI + 1]));
    return result;
}

std::array<float, 4>
color(const OscArguments& pArguments, size_t pIndex)
{
    const std::vector<float> numbers = pArguments.numbers(pIndex);
    return { { numbers[0], numbers[1], numbers[2], numbers[3] } };
}

} // namespace

ControlListener::ControlListener(SimulationSender& pSender, SkeletonTracker& pSkeletonTracker)
: mSender(pSender)
, mSkeletonTracker(pSkeletonTracker)
, mConfigFolder(".")
{
    addSimulationCommands();
    addSegmentCommands();
    addStructureCommands();
    addMovementCommands();
    addNeuronCommands();
    addMotorCommands();
    addSensorCommands();
    addBoundaryCommands();
    addSkeletonCommands();
    addFileCommands();
    addSceneCommands();
    addSenderCommands();
    addRenderCommands();
    addStyleCommands();
    addUnsupportedCommands();
}

void
ControlListener::setRenderFunctions(const GatherSettings& pGather, const ApplySettings& pApply)
{
    mGatherSettings = pGather;
    mApplySettings = pApply;
}

void
ControlListener::setSceneFunctions(const SelectScene& pSelectScene, const SelectSceneState& pSelectState)
{
    mSelectScene = pSelectScene;
    mSelectSceneState = pSelectState;
}

void
ControlListener::setSceneFileFunctions(const NewScene& pNewScene, const SaveScene& pSaveScene, const SaveSceneState& pSaveState)
{
    mNewScene = pNewScene;
    mSaveScene = pSaveScene;
    mSaveSceneState = pSaveState;
}

void
ControlListener::add(const std::string& pAddress, const std::string& pSignature, const Function& pFunction)
{
    mCommands.insert({ pAddress, { pSignature, OscSignature(pSignature), pFunction } });
}

void
ControlListener::execute(const OscMessage& pMessage)
{
    const auto unsupported = mUnsupportedCommands.find(pMessage.mAddress);
    if (unsupported != mUnsupportedCommands.end()) throw OscException(pMessage.mAddress + ": " + unsupported->second);

    const auto range = mCommands.equal_range(pMessage.mAddress);
    if (range.first == range.second) throw OscException(pMessage.mAddress + ": unknown command");

    // the version of the command that fits best
    const Command* bestCommand = nullptr;
    OscArguments bestArguments;
    int bestCount = 0;
    std::string signatures;

    for (auto command = range.first; command != range.second; ++command)
    {
        signatures += std::string(signatures.empty() ? "" : " or ") + "(" + command->second.mSignatureText + ")";

        OscArguments arguments;
        const int conversionCount = command->second.mSignature.match(pMessage, arguments);
        if (conversionCount < 0 || (bestCommand != nullptr && conversionCount >= bestCount)) continue;

        bestCommand = &command->second;
        bestArguments = arguments;
        bestCount = conversionCount;
    }

    if (bestCommand == nullptr) throw OscException(pMessage.mAddress + ": wrong values, expected " + signatures);

    try
    {
        bestCommand->mFunction(bestArguments);
    }
    catch (const std::exception& exception)
    {
        throw OscException(pMessage.mAddress + ": " + exception.what());
    }
}

std::vector<std::string>
ControlListener::commandNames() const
{
    std::vector<std::string> names;
    for (const auto& command : mCommands)
    {
        if (names.empty() || names.back() != command.first) names.push_back(command.first);
    }
    return names;
}

void
ControlListener::addSimulationCommands()
{
    add("/SetSpringSimStepSize", "f", [](const OscArguments& a) { BodySimulation::get().setSpringSimStepSize(a.number(0)); });
    add("/SetSpringSimStepCount", "i", [](const OscArguments& a) { BodySimulation::get().setSpringSimStepCount(requireRange(a.integer(0), 0, 1000, "the step count")); });
    add("/SetDamping", "f", [](const OscArguments& a) { SpringSimulation::get().setDamping(a.number(0)); });
    add("/SetGravity", "f3", [](const OscArguments& a) { SpringSimulation::get().setGravity(a.vector<3>(0)); });
    add("/SetViscosityScale", "f", [](const OscArguments& a) { SpringSimulation::get().setViscosityScale(a.number(0)); });
    add("/SetPropulsionScale", "f", [](const OscArguments& a) { SpringSimulation::get().setPropulsionScale(a.number(0)); });

    add("/SetMedium", "s", [](const OscArguments& a)
    {
        const std::string& name = a.text(0);
        if (name != "Original" && name != "Physical") throw OscException("unknown medium '" + name + "', expected Original or Physical");
        SpringSimulation::get().setMedium(name == "Physical" ? Medium::Physical : Medium::Original);
    });
    // negative values would push the creatures instead of slowing them down
    add("/SetMediumDrag", "f", [](const OscArguments& a)
    {
        if (!(a.number(0) >= 0.0f)) throw OscException("the drag can't be negative");
        SpringSimulation::get().setDrag(a.number(0));
    });
    add("/SetMediumDragRatio", "f", [](const OscArguments& a)
    {
        if (!(a.number(0) >= 0.0f)) throw OscException("the drag ratio can't be negative");
        SpringSimulation::get().setDragRatio(a.number(0));
    });

    add("/SetGroundActive", "i", [](const OscArguments& a) { SpringSimulation::get().ground().setActive(a.flag(0)); });
    add("/SetGroundHeight", "f", [](const OscArguments& a) { SpringSimulation::get().ground().setHeight(a.number(0)); });
    add("/SetGroundNormal", "f3", [](const OscArguments& a)
    {
        if (a.vector<3>(0).isZero(0.0f)) throw OscException("the normal can't be zero");
        SpringSimulation::get().ground().setNormal(a.vector<3>(0));
    });
    add("/SetGroundFriction", "f", [](const OscArguments& a)
    {
        if (!(a.number(0) >= 0.0f)) throw OscException("the friction can't be negative");
        SpringSimulation::get().ground().setFriction(a.number(0));
    });

    add("/ClearSimulation", "", [this](const OscArguments&)
    {
        BodySimulation& simulation = BodySimulation::get();
        simulation.removeMotorNeurons();
        simulation.removeSensorNeurons();
        simulation.removeBodySegments();
        simulation.removeBoundaries();
        NeuralSimulation::get().removeNeurons();
        if (mCleared) mCleared();
    });

    // as in the original software, the name is a regular expression without "_reg_"
    add("/RemoveCreature", "s", [](const OscArguments& a)
    {
        BodySimulation& simulation = BodySimulation::get();
        NeuralSimulation& neuralSimulation = NeuralSimulation::get();
        remove(simulation.bodySegments(a.text(0)));
        remove(neuralSimulation.neurons(a.text(0)));
    });
}

void
ControlListener::addSegmentCommands()
{
    // for one spring or mass point, or all of them if the index is negative
    using IndexSetter = void (BodySegment::*)(int, float);
    const auto addIndexed = [this](const std::string& pAddress, IndexSetter pSetter)
    {
        add(pAddress, "t i f", [pSetter](const OscArguments& a)
        {
            for (BodySegment* segment : segments(a, 0)) (segment->*pSetter)(a.integer(1), a.number(2));
        });
    };
    addIndexed("/SetBodySegmentSpringLength", &BodySegment::setSpringLength);
    addIndexed("/SetBodySegmentSpringLengthStiffness", &BodySegment::setSpringLengthStiffness);
    addIndexed("/SetBodySegmentSpringDirStiffness", &BodySegment::setSpringDirStiffness);
    addIndexed("/SetBodySegmentSpringDamping", &BodySegment::setSpringDamping);
    addIndexed("/SetBodySegmentPointMass", &BodySegment::setPointMass);
    addIndexed("/SetBodySegmentWidth", &BodySegment::setWidth);

    add("/SetBodySegmentSpringType", "t i s", [](const OscArguments& a)
    {
        const SpringType type = springType(a.text(2));
        for (BodySegment* segment : segments(a, 0)) segment->setSpringType(a.integer(1), type);
    });
    add("/SetBodySegmentSpringTwistStiffness", "t i f", [](const OscArguments& a)
    {
        const int index = a.integer(1);
        const std::vector<BodySegment*> selected = segments(a, 0);
        for (const BodySegment* segment : selected)
        {
            const DirSpring* spring = index < 0 ? nullptr : segment->spring(index);
            if (spring != nullptr && spring->type() != SpringType::Angled) throw OscException("spring " + std::to_string(index) + " of body segment '" + segment->name() + "' is not an AngleSpring");
        }
        for (BodySegment* segment : selected) segment->setSpringTwistStiffness(index, a.number(2));
    });

    add("/SetBodySegmentWidth", "t f*", [](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0)) segment->setWidthProfile(a.numbers(1));
    });

    for (const std::string address : { "/SetBodySegmentDir", "/SetBodySegmentSpringDir" })
    {
        add(address, "t i f3", [](const OscArguments& a)
        {
            for (BodySegment* segment : segments(a, 0)) segment->setDir(a.integer(1), a.vector<3>(2));
        });
    }
    add("/AddBodySegmentDir", "t i f3", [](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0)) segment->addDir(a.integer(1), a.vector<3>(2));
    });

    // for springs that are added later
    using Setter = void (BodySegment::*)(float);
    const std::vector<Setter> setters = {
        &BodySegment::setPointMass,
        &BodySegment::setSpringLength,
        &BodySegment::setSpringLengthStiffness,
        &BodySegment::setSpringDirStiffness,
        &BodySegment::setSpringDamping,
        &BodySegment::setWidth };
    const std::vector<std::string> names = { "PointMass", "SpringLength", "SpringLengthStiffness", "SpringDirStiffness", "SpringDamping", "Width" };

    for (size_t sI = 0; sI < setters.size(); ++sI)
    {
        const Setter setter = setters[sI];
        add("/ConfigureBodySegment" + names[sI], "t f", [setter](const OscArguments& a)
        {
            for (BodySegment* segment : segments(a, 0)) (segment->*setter)(a.number(1));
        });
    }
    add("/ConfigureBodySegmentSpringType", "t s", [](const OscArguments& a)
    {
        const SpringType type = springType(a.text(1));
        for (BodySegment* segment : segments(a, 0)) segment->setSpringType(type);
    });
    add("/ConfigureBodySegmentSpringTwistStiffness", "t f", [](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0)) segment->setSpringTwistStiffness(a.number(1));
    });
    add("/ConfigureBodySegmentProperties", "t f f f f f f", [setters](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0))
        {
            for (size_t sI = 0; sI < setters.size(); ++sI) (segment->*setters[sI])(a.number(sI + 1));
        }
    });

    // masses, lengths, directions, widths, length stiffnesses, direction stiffnesses, dampings
    const auto change = [](const OscArguments& a)
    {
        const std::vector<float> masses = a.numbers(1);
        const std::vector<float> lengths = a.numbers(2);
        const std::vector<float> directions = a.numbers(3);
        const std::vector<float> widths = a.numbers(4);
        const std::vector<float> lengthStiffnesses = a.numbers(5);
        const std::vector<float> dirStiffnesses = a.numbers(6);
        const std::vector<float> dampings = a.numbers(7);

        const size_t count = lengths.size();
        if (masses.size() != count + 1 || widths.size() != count + 1 || directions.size() != count * 3 || lengthStiffnesses.size() != count || dirStiffnesses.size() != count || dampings.size() != count) throw OscException("the numbers of values don't fit together");

        const auto direction = [&](size_t pIndex) { return Vectorf<3>(directions[pIndex * 3], directions[pIndex * 3 + 1], directions[pIndex * 3 + 2]); };

        for (BodySegment* segment : segments(a, 0))
        {
            while (segment->springs().size() > count) segment->shorten();
            for (size_t sI = segment->springs().size(); sI < count; ++sI) segment->extend(direction(sI).normalized() * lengths[sI]);

            for (int sI = 0; sI < static_cast<int>(count); ++sI)
            {
                segment->setSpringLength(sI, lengths[sI]);
                segment->setDir(sI, direction(sI));
                segment->setSpringLengthStiffness(sI, lengthStiffnesses[sI]);
                segment->setSpringDirStiffness(sI, dirStiffnesses[sI]);
                segment->setSpringDamping(sI, dampings[sI]);
            }
            for (int pI = 0; pI <= static_cast<int>(count); ++pI)
            {
                segment->setPointMass(pI, masses[pI]);
                segment->setWidth(pI, widths[pI]);
            }
        }
    };
    add("/ChangeBodySegment", "t f* f* f* f* f* f* f*", change);
    add("/ChangeBodySegment", "t f* f* f* f* f* f* f* f", [change](const OscArguments& a)
    {
        requireImmediate(a.number(8));
        change(a);
    });
}

void
ControlListener::addStructureCommands()
{
    const std::string addAddress = "/AddBodySegment";
    add(addAddress, "f3 f3 i f f", [](const OscArguments& a) // root position, direction, root fixed, width, duration
    {
        requireImmediate(a.number(4));
        BodySegment* segment = new BodySegment(a.vector<3>(0));
        segment->fixRoot(a.flag(2));
        segment->extend(a.vector<3>(1), a.number(3));
    });
    add(addAddress, "s f3 f3 i f f", [](const OscArguments& a) // name, then the same
    {
        requireImmediate(a.number(5));
        requireNew(BodySimulation::get().bodySegments(), a.text(0), "body segment");
        BodySegment* segment = new BodySegment(a.text(0), a.vector<3>(1));
        segment->fixRoot(a.flag(3));
        segment->extend(a.vector<3>(2), a.number(4));
    });

    const auto addBranch = [](const std::string& pName, const std::string& pPreviousName, int pPointIndex, const Vectorf<3>& pDirection, float pPreviousWidth, float pWidth)
    {
        const std::vector<BodySegment*>& all = BodySimulation::get().bodySegments();
        requireNew(all, pName, "body segment");
        BodySegment* previous = byName(all, pPreviousName, "body segment");
        const int pointIndex = pPointIndex < 0 ? static_cast<int>(previous->springs().size()) : pPointIndex;
        requirePoint(*previous, pointIndex);
        new BodySegment(pName, previous, pointIndex, pDirection, pPreviousWidth, pWidth);
    };
    add(addAddress, "s f3 f s i f", [addBranch](const OscArguments& a) // name, direction, width, previous segment, mass point, duration
    {
        requireImmediate(a.number(5));
        addBranch(a.text(0), a.text(3), a.integer(4), a.vector<3>(1), 0.0f, a.number(2));
    });
    add(addAddress, "s s i f3 f f f", [addBranch](const OscArguments& a) // name, previous segment, mass point, direction, width, previous width, duration
    {
        requireImmediate(a.number(6));
        addBranch(a.text(0), a.text(1), a.integer(2), a.vector<3>(3), a.number(5), a.number(4));
    });

    const auto setPreviousWidth = [](BodySegment* pSegment, float pWidth)
    {
        const int springIndex = static_cast<int>(pSegment->springs().size()) - 1;
        if (pWidth >= 0.0f && springIndex > 0) pSegment->setWidth(springIndex, pWidth);
    };
    add("/ExtendBodySegment", "t f3 f", [](const OscArguments& a) // direction, duration
    {
        requireImmediate(a.number(2));
        for (BodySegment* segment : segments(a, 0)) segment->extend(a.vector<3>(1));
    });
    add("/ExtendBodySegment", "t f3 f f f", [setPreviousWidth](const OscArguments& a) // direction, width, previous width, duration
    {
        requireImmediate(a.number(4));
        for (BodySegment* segment : segments(a, 0))
        {
            segment->extend(a.vector<3>(1), a.number(2));
            setPreviousWidth(segment, a.number(3));
        }
    });
    // direction, width, previous width, point mass, length stiffness, direction stiffness, damping, duration
    add("/ExtendBodySegment", "t f3 f f f f f f f", [setPreviousWidth](const OscArguments& a)
    {
        requireImmediate(a.number(8));
        for (BodySegment* segment : segments(a, 0))
        {
            segment->extend(a.vector<3>(1), a.number(4), a.number(5), a.number(6), a.number(7), a.number(2));
            setPreviousWidth(segment, a.number(3));
        }
    });

    const auto shrink = [](const std::vector<BodySegment*>& pSegments, int pSpringCount)
    {
        if (pSpringCount < 1) throw OscException("at least one spring must be removed");
        std::vector<BodySegment*> removed;
        for (BodySegment* segment : pSegments)
        {
            if (pSpringCount >= static_cast<int>(segment->springs().size())) removed.push_back(segment);
            else for (int i = 0; i < pSpringCount; ++i) segment->shorten();
        }
        remove(removed);
    };
    add("/ShrinkBodySegment", "t f", [shrink](const OscArguments& a) { requireImmediate(a.number(1)); shrink(segments(a, 0), 1); });
    add("/ShrinkBodySegment", "t f f", [shrink](const OscArguments& a) { requireImmediate(a.number(2)); shrink(segments(a, 0), 1); });
    add("/ShrinkBodySegment", "t i f", [shrink](const OscArguments& a) { requireImmediate(a.number(2)); shrink(segments(a, 0), a.integer(1)); });
    add("/ShrinkBodySegment", "t i f f", [shrink](const OscArguments& a) { requireImmediate(a.number(3)); shrink(segments(a, 0), a.integer(1)); });

    const auto removeSegments = [](const OscArguments& a) { remove(segments(a, 0)); };
    add("/RemoveBodySegment", "t", removeSegments);
    add("/RemoveBodySegment", "t f", [removeSegments](const OscArguments& a) { requireImmediate(a.number(1)); removeSegments(a); });

    add("/FractureBodySegment", "s i s", [](const OscArguments& a)
    {
        const std::vector<BodySegment*>& all = BodySimulation::get().bodySegments();
        BodySegment* segment = byName(all, a.text(0), "body segment");
        requireNew(all, a.text(2), "body segment");
        if (segment->fracture(a.integer(1), a.text(2)) == nullptr) throw OscException("body segments can only break between their first and last mass point");
    });
    add("/AppendBodySegments", "t t", [](const OscArguments& a)
    {
        forPairs(segments(a, 0), segments(a, 1), [](BodySegment* pSegment1, BodySegment* pSegment2) { pSegment1->append(pSegment2); });
    });
    add("/AttachBodySegments", "t t", [](const OscArguments& a)
    {
        forPairs(segments(a, 0), segments(a, 1), [](BodySegment* pSegment1, BodySegment* pSegment2) { pSegment1->attach(pSegment2); });
    });
    add("/AttachBodySegments", "t t i", [](const OscArguments& a)
    {
        const int index = a.integer(2);
        forPairs(segments(a, 0), segments(a, 1), [index](BodySegment* pSegment1, BodySegment* pSegment2)
        {
            if (index < 0) pSegment1->attach(pSegment2);
            else
            {
                requirePoint(*pSegment1, index);
                pSegment1->attach(pSegment2, index);
            }
        });
    });
    add("/DetachBodySegments", "t", [](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0)) segment->detach();
    });
    add("/DetachBodySegments", "t t", [](const OscArguments& a)
    {
        forPairs(segments(a, 0), segments(a, 1), [](BodySegment* pSegment1, BodySegment* pSegment2) { pSegment1->detach(pSegment2); });
    });
}

void
ControlListener::addMovementCommands()
{
    // Several segments are moved and turned together. The update at the end also keeps everything in the
    // plane if the simulation has two dimensions.
    add("/SetBodySegmentPosition", "t f3", [](const OscArguments& a)
    {
        const std::vector<MassPoint*> points = massPoints(segments(a, 0));
        if (points.empty()) return;

        const Vectorf<3> offset = a.vector<3>(1) - center(points);
        for (MassPoint* point : points) point->setPosition(point->position() + offset);
        SpringSimulation::get().update();
    });
    add("/SetBodySegmentDirection", "t f3", [](const OscArguments& a)
    {
        const std::vector<BodySegment*> selected = segments(a, 0);
        Vectorf<3> target = a.vector<3>(1);
        Vectorf<3> direction = Vectorf<3>::Zero();
        for (const BodySegment* segment : selected)
        {
            for (const DirSpring* spring : segment->springs()) direction += spring->direction();
        }
        if (SpringSimulation::get().space() == SimulationSpace::Planar) target.z() = 0.0f;
        if (target.norm() == 0.0f) throw OscException("the direction must not be zero");
        if (direction.norm() == 0.0f) return;

        const std::vector<MassPoint*> points = massPoints(selected);
        const Vectorf<3> pivot = center(points);
        Eigen::Quaternionf rotation = Eigen::Quaternionf::FromTwoVectors(direction, target);
        if (SpringSimulation::get().space() == SimulationSpace::Planar)
        {
            // for opposite directions, the other rotation could turn the creature around another axis
            const float angle = std::atan2(target.y(), target.x()) - std::atan2(direction.y(), direction.x());
            rotation = Eigen::AngleAxisf(angle, Vectorf<3>::UnitZ());
        }
        for (MassPoint* point : points) point->setPosition(pivot + rotation * (point->position() - pivot));
        SpringSimulation::get().update();
    });

    const auto movePoint = [this](const std::string& pAddress, bool pRelative)
    {
        add(pAddress, "t i f3", [pRelative](const OscArguments& a)
        {
            for (BodySegment* segment : segments(a, 0))
            {
                requirePoint(*segment, a.integer(1));
                MassPoint* point = segment->massPoint(a.integer(1));
                point->setPosition(pRelative ? Vectorf<3>(point->position() + a.vector<3>(2)) : a.vector<3>(2));
            }
            SpringSimulation::get().update();
        });
    };
    movePoint("/SetPointPosition", false);
    movePoint("/ChangePointPosition", true);

    // a single push, only for the next simulation step
    add("/SetBodySegmentAttraction", "t i f3 f", [](const OscArguments& a)
    {
        for (BodySegment* segment : segments(a, 0))
        {
            requirePoint(*segment, a.integer(1));
            MassPoint* point = segment->massPoint(a.integer(1));
            const Vectorf<3> direction = a.vector<3>(2) - point->position();
            if (direction.norm() > 0.0f) point->addForce(direction.normalized() * a.number(3));
        }
    });

    const auto attractions = [](const OscArguments& a) { return select(BodySimulation::get().pointAttractions(), a, 0, "point attraction"); };
    const auto addAttraction = [](const OscArguments& a) // name, segment, mass point, position, force
    {
        BodySimulation& simulation = BodySimulation::get();
        const BodySegment* segment = byName(simulation.bodySegments(), a.text(1), "body segment");
        requirePoint(*segment, a.integer(2));

        delete simulation.pointAttraction(a.text(0));
        new PointAttraction(a.text(0), a.text(1), a.integer(2), a.vector<3>(3), a.number(4));
    };
    add("/AddPointAttraction", "s s i f3 f", addAttraction);
    add("/AddPointAttraction", "s s i f3 f f", [addAttraction](const OscArguments& a) { requireImmediate(a.number(5)); addAttraction(a); });

    const auto changeAttraction = [attractions](const OscArguments& a)
    {
        for (PointAttraction* attraction : attractions(a))
        {
            attraction->setPosition(a.vector<3>(1));
            attraction->setForce(a.number(2));
        }
    };
    add("/ChangePointAttraction", "t f3 f", changeAttraction);
    add("/ChangePointAttraction", "t f3 f f", [changeAttraction](const OscArguments& a) { requireImmediate(a.number(3)); changeAttraction(a); });

    const auto removeAttractions = [attractions](const OscArguments& a) { remove(attractions(a)); };
    add("/RemovePointAttraction", "t", removeAttractions);
    add("/RemovePointAttraction", "t f", [removeAttractions](const OscArguments& a) { requireImmediate(a.number(1)); removeAttractions(a); });
}

void
ControlListener::addNeuronCommands()
{
    // activity, min activity, max activity, gain, decay, fire threshold, fire decay, refractory period
    add("/CreateNeuron", "f f f f f f f i", [](const OscArguments& a)
    {
        new Neuron(a.number(0), a.number(1), a.number(2), a.number(3), a.number(4), a.number(5), a.number(6), requireRange(a.integer(7), 0, 1000000, "the refractory period"));
    });
    add("/CreateNeuron", "s f f f f f f f i", [](const OscArguments& a)
    {
        requireNew(NeuralSimulation::get().neurons(), a.text(0), "neuron");
        new Neuron(a.text(0), a.number(1), a.number(2), a.number(3), a.number(4), a.number(5), a.number(6), a.number(7), requireRange(a.integer(8), 0, 1000000, "the refractory period"));
    });

    // motors and sensors with the same name are also deleted, as in the original software
    add("/RemoveNeuron", "t", [](const OscArguments& a)
    {
        const std::vector<Neuron*> selected = neurons(a, 0);
        for (const Neuron* neuron : selected)
        {
            delete BodySimulation::get().motorNeuron(neuron->name());
            delete BodySimulation::get().sensorNeuron(neuron->name());
        }
        remove(selected);
    });

    add("/ConnectNeurons", "t t f i", [](const OscArguments& a) // neuron 1, neuron 2, scale, delay
    {
        const float scale = a.number(2);
        const int delay = requireRange(a.integer(3), 0, 1000000, "the delay");
        const std::vector<Neuron*> targets = neurons(a, 1);
        for (Neuron* neuron1 : neurons(a, 0))
        {
            for (Neuron* neuron2 : targets) neuron1->connect(neuron2, scale, delay);
        }
    });
    add("/DisconnectNeurons", "t t", [](const OscArguments& a)
    {
        const std::vector<Neuron*> targets = neurons(a, 1);
        for (Neuron* neuron1 : neurons(a, 0))
        {
            for (Neuron* neuron2 : targets) neuron1->disconnect(neuron2);
        }
    });

    using Setter = void (Neuron::*)(float);
    const auto addSetter = [this](const std::string& pAddress, Setter pSetter)
    {
        add(pAddress, "t f", [pSetter](const OscArguments& a)
        {
            for (Neuron* neuron : neurons(a, 0)) (neuron->*pSetter)(a.number(1));
        });
    };
    addSetter("/SetNeuronActivity", &Neuron::setActivity);
    addSetter("/AddNeuronActivity", &Neuron::addActivity);
    addSetter("/SetNeuronMinActivity", &Neuron::setMinActivity);
    addSetter("/SetNeuronMaxActivity", &Neuron::setMaxActivity);
    addSetter("/SetNeuronGain", &Neuron::setGain);
    addSetter("/SetNeuronDecay", &Neuron::setDecay);
    addSetter("/SetNeuronFireThreshold", &Neuron::setFireThreshold);
    addSetter("/SetNeuronFireDecay", &Neuron::setFireDecay);
    add("/SetNeuronRefractoryPeriod", "t i", [](const OscArguments& a)
    {
        for (Neuron* neuron : neurons(a, 0)) neuron->setRefractoryPeriod(requireRange(a.integer(1), 0, 1000000, "the refractory period"));
    });

    const auto connections = [](const OscArguments& a)
    {
        const std::vector<Neuron*> targets = neurons(a, 1);
        std::vector<NeuralConnection*> result;
        for (Neuron* neuron1 : neurons(a, 0))
        {
            for (NeuralConnection* connection : neuron1->outputConnections())
            {
                if (std::find(targets.begin(), targets.end(), connection->neuron2()) != targets.end()) result.push_back(connection);
            }
        }
        return result;
    };
    add("/SetNeuralConnectionScale", "t t f", [connections](const OscArguments& a)
    {
        for (NeuralConnection* connection : connections(a)) connection->setScale(a.number(2));
    });
    add("/SetNeuralConnectionDelay", "t t i", [connections](const OscArguments& a)
    {
        for (NeuralConnection* connection : connections(a)) connection->setDelay(requireRange(a.integer(2), 0, 1000000, "the delay"));
    });
}

namespace
{

/// name, neuron, segment, spring index
template<typename Type>
Type*
createActuator(const OscArguments& a)
{
    const std::string& segmentName = a.text(2);
    const BodySegment* segment = byName(BodySimulation::get().bodySegments(), segmentName, "body segment");
    byName(NeuralSimulation::get().neurons(), a.text(1), "neuron");
    if (a.integer(3) < 0 || a.integer(3) >= static_cast<int>(segment->springs().size())) throw OscException("body segment '" + segmentName + "' has no spring " + std::to_string(a.integer(3)));

    return new Type(a.text(0), a.text(1), segmentName, a.integer(3));
}

template<typename Type, typename Actuator>
void
setDirections(const std::vector<Actuator*>& pActuators, const Vectorf<3>& pMin, const Vectorf<3>& pMax)
{
    for (Actuator* object : pActuators)
    {
        Type* actuator = dynamic_cast<Type*>(object);
        if (actuator == nullptr) continue;

        actuator->setMinDirection(pMin);
        actuator->setMaxDirection(pMax);
    }
}

template<typename Type, typename Actuator>
void
setAngles(const std::vector<Actuator*>& pActuators, const Vectorf<3>& pMin, const Vectorf<3>& pMax)
{
    for (Actuator* object : pActuators)
    {
        Type* actuator = dynamic_cast<Type*>(object);
        if (actuator == nullptr) continue;

        actuator->setMinAngles(pMin);
        actuator->setMaxAngles(pMax);
    }
}

/// name, neuron, segment, spring index
void
requireAngleSpring(const OscArguments& a)
{
    const DirSpring* spring = byName(BodySimulation::get().bodySegments(), a.text(2), "body segment")->spring(a.integer(3));
    if (spring != nullptr && spring->type() != SpringType::Angled) throw OscException("spring " + std::to_string(a.integer(3)) + " of body segment '" + a.text(2) + "' is not an angled spring");
}

template<typename Type, typename Actuator>
void
setLengths(const std::vector<Actuator*>& pActuators, float pMin, float pMax)
{
    for (Actuator* object : pActuators)
    {
        Type* actuator = dynamic_cast<Type*>(object);
        if (actuator == nullptr) continue;

        actuator->setMinLength(pMin);
        actuator->setMaxLength(pMax);
    }
}

} // namespace

void
ControlListener::addMotorCommands()
{
    const auto motors = [](const OscArguments& a) { return select(BodySimulation::get().motorNeurons(), a, 0, "motor"); };

    const auto createDir = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().motorNeurons(), a.text(0), "motor");
        setDirections<DirMotor>(std::vector<DirMotor*>{ createActuator<DirMotor>(a) }, a.vector<3>(4), a.vector<3>(5));
    };
    add("/CreateDirMotor", "s s s i f3 f3", createDir);
    add("/CreateDirMotor", "s s s i f3 f3 f", [createDir](const OscArguments& a) { requireImmediate(a.number(6)); createDir(a); });

    const auto createLength = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().motorNeurons(), a.text(0), "motor");
        setLengths<LengthMotor>(std::vector<LengthMotor*>{ createActuator<LengthMotor>(a) }, a.number(4), a.number(5));
    };
    add("/CreateLengthMotor", "s s s i f f", createLength);
    add("/CreateLengthMotor", "s s s i f f f", [createLength](const OscArguments& a) { requireImmediate(a.number(6)); createLength(a); });

    const auto createAngle = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().motorNeurons(), a.text(0), "motor");
        requireAngleSpring(a);
        setAngles<AngleMotor>(std::vector<AngleMotor*>{ createActuator<AngleMotor>(a) }, a.vector<3>(4), a.vector<3>(5));
    };
    add("/CreateAngleMotor", "s s s i f3 f3", createAngle);

    const auto removeMotors = [motors](const OscArguments& a) { remove(motors(a)); };
    add("/RemoveMotor", "t", removeMotors);
    add("/RemoveMotor", "t f", [removeMotors](const OscArguments& a) { requireImmediate(a.number(1)); removeMotors(a); });

    add("/SetMotorDir", "t f3 f3", [motors](const OscArguments& a) { setDirections<DirMotor>(motors(a), a.vector<3>(1), a.vector<3>(2)); });
    add("/SetMotorAngle", "t f3 f3", [motors](const OscArguments& a) { setAngles<AngleMotor>(motors(a), a.vector<3>(1), a.vector<3>(2)); });
    add("/SetMotorLength", "t f f", [motors](const OscArguments& a) { setLengths<LengthMotor>(motors(a), a.number(1), a.number(2)); });
    add("/SetMotorEffectScale", "t f", [motors](const OscArguments& a)
    {
        for (MotorNeuron* motor : motors(a)) motor->setEffectScale(a.number(1));
    });
}

void
ControlListener::addSensorCommands()
{
    const auto sensors = [](const OscArguments& a) { return select(BodySimulation::get().sensorNeurons(), a, 0, "sensor"); };

    const auto createDir = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().sensorNeurons(), a.text(0), "sensor");
        setDirections<DirSensor>(std::vector<DirSensor*>{ createActuator<DirSensor>(a) }, a.vector<3>(4), a.vector<3>(5));
    };
    add("/CreateDirSensor", "s s s i f3 f3", createDir);
    add("/CreateDirSensor", "s s s i f3 f3 f", [createDir](const OscArguments& a) { requireImmediate(a.number(6)); createDir(a); });

    const auto createLength = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().sensorNeurons(), a.text(0), "sensor");
        setLengths<LengthSensor>(std::vector<LengthSensor*>{ createActuator<LengthSensor>(a) }, a.number(4), a.number(5));
    };
    add("/CreateLengthSensor", "s s s i f f", createLength);
    add("/CreateLengthSensor", "s s s i f f f", [createLength](const OscArguments& a) { requireImmediate(a.number(6)); createLength(a); });

    const auto createAngle = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().sensorNeurons(), a.text(0), "sensor");
        requireAngleSpring(a);
        setAngles<AngleSensor>(std::vector<AngleSensor*>{ createActuator<AngleSensor>(a) }, a.vector<3>(4), a.vector<3>(5));
    };
    add("/CreateAngleSensor", "s s s i f3 f3", createAngle);

    const auto createTouch = [](const OscArguments& a)
    {
        requireNew(BodySimulation::get().sensorNeurons(), a.text(0), "sensor");
        return createActuator<TouchSensor>(a);
    };
    add("/CreateTouchSensor", "s s s i", [createTouch](const OscArguments& a) { createTouch(a); });
    add("/CreateTouchSensor", "s s s i f f", [createTouch](const OscArguments& a)
    {
        TouchSensor* sensor = createTouch(a);
        sensor->setMinTouch(a.number(4));
        sensor->setMaxTouch(a.number(5));
    });

    const auto removeSensors = [sensors](const OscArguments& a) { remove(sensors(a)); };
    add("/RemoveSensor", "t", removeSensors);
    add("/RemoveSensor", "t f", [removeSensors](const OscArguments& a) { requireImmediate(a.number(1)); removeSensors(a); });

    add("/SetSensorDir", "t f3 f3", [sensors](const OscArguments& a) { setDirections<DirSensor>(sensors(a), a.vector<3>(1), a.vector<3>(2)); });
    add("/SetSensorAngle", "t f3 f3", [sensors](const OscArguments& a) { setAngles<AngleSensor>(sensors(a), a.vector<3>(1), a.vector<3>(2)); });
    add("/SetSensorLength", "t f f", [sensors](const OscArguments& a) { setLengths<LengthSensor>(sensors(a), a.number(1), a.number(2)); });
    add("/SetSensorTouch", "t f f", [sensors](const OscArguments& a)
    {
        for (SensorNeuron* sensor : sensors(a))
        {
            TouchSensor* touchSensor = dynamic_cast<TouchSensor*>(sensor);
            if (touchSensor == nullptr) continue;
            touchSensor->setMinTouch(a.number(1));
            touchSensor->setMaxTouch(a.number(2));
        }
    });
}

void
ControlListener::addBoundaryCommands()
{
    add("/AddBoundary", "s f2*", [](const OscArguments& a) // name, x and y of each point
    {
        const std::vector<Vectorf<2>> points = vertices(a.numbers(1));
        Boundary* boundary = BodySimulation::get().boundary(a.text(0));
        if (boundary != nullptr) boundary->setVertices(points);
        else BodySimulation::get().addBoundary(Boundary(a.text(0), points));
    });
    add("/AddBoundary", "s f2* i", [](const OscArguments& a) // also whether creatures stay inside or outside
    {
        const std::vector<Vectorf<2>> points = vertices(a.numbers(1));
        Boundary* boundary = BodySimulation::get().boundary(a.text(0));
        if (boundary != nullptr) boundary->setVertices(points);
        else boundary = BodySimulation::get().addBoundary(Boundary(a.text(0), points));
        boundary->setOuterBoundary(a.flag(2));
    });
    add("/RemoveBoundary", "t", [](const OscArguments& a)
    {
        std::vector<std::string> names;
        for (const Boundary* boundary : boundaries(a, 0)) names.push_back(boundary->name());
        for (const std::string& name : names) BodySimulation::get().removeBoundary(name);
    });

    const auto setContour = [](const OscArguments& a)
    {
        const std::vector<Vectorf<2>> points = vertices(a.numbers(1));
        for (Boundary* boundary : boundaries(a, 0)) boundary->setVertices(points);
    };
    add("/SetBoundaryContour", "t f2*", setContour);
    add("/SetBoundaryContour", "t f2* f", [setContour](const OscArguments& a) { requireImmediate(a.number(2)); setContour(a); });

    const auto setDepth = [](const OscArguments& a)
    {
        for (Boundary* boundary : boundaries(a, 0)) boundary->setDepth(a.vector<2>(1)[0], a.vector<2>(1)[1]);
    };
    add("/SetBoundaryDepth", "t f2", setDepth);
    add("/SetBoundaryDepth", "t f2 f", [setDepth](const OscArguments& a) { requireImmediate(a.number(2)); setDepth(a); });

    using FlagSetter = void (Boundary::*)(bool);
    const auto addFlag = [this](const std::string& pAddress, FlagSetter pSetter)
    {
        add(pAddress, "t i", [pSetter](const OscArguments& a)
        {
            for (Boundary* boundary : boundaries(a, 0)) (boundary->*pSetter)(a.flag(1));
        });
    };
    addFlag("/SetBoundaryOuter", &Boundary::setOuterBoundary);
    addFlag("/SetBoundaryActive", &Boundary::setActive);
    addFlag("/SetBoundaryCollisionActive", &Boundary::setCollisionActive);
    addFlag("/SetBoundaryRepulsionActive", &Boundary::setRepulsionActive);
    addFlag("/SetBoundaryWrapActive", &Boundary::setWrapActive);

    using Setter = void (Boundary::*)(float);
    const auto addSetter = [this](const std::string& pAddress, Setter pSetter)
    {
        const Function set = [pSetter](const OscArguments& a)
        {
            for (Boundary* boundary : boundaries(a, 0)) (boundary->*pSetter)(a.number(1));
        };
        add(pAddress, "t f", set);
        add(pAddress, "t f f", [set](const OscArguments& a) { requireImmediate(a.number(2)); set(a); });
    };
    addSetter("/SetBoundaryRepulsionDistance", &Boundary::setRepulsionDistance);
    addSetter("/SetBoundaryRepulsionAmount", &Boundary::setRepulsionAmount);
    addSetter("/SetBoundaryFriction", &Boundary::setFriction);

    add("/AddBoundaryAssignment", "s", [](const OscArguments& a) // boundary, for all segments
    {
        byName(BodySimulation::get().boundaries(), a.text(0), "boundary");
        BodySimulation::get().addBoundaryAssignment(a.text(0));
    });
    add("/AddBoundaryAssignment", "t s", [](const OscArguments& a) // segment, boundary
    {
        byName(BodySimulation::get().boundaries(), a.text(1), "boundary");
        for (const BodySegment* segment : segments(a, 0)) BodySimulation::get().addBoundaryAssignment(segment->name(), a.text(1));
    });
    add("/RemoveBoundaryAssignment", "", [](const OscArguments&) { BodySimulation::get().removeBoundaryAssignments(); });
    add("/RemoveBoundaryAssignment", "s", [](const OscArguments& a)
    {
        byName(BodySimulation::get().boundaries(), a.text(0), "boundary");
        BodySimulation::get().removeBoundaryAssignment(a.text(0));
    });
    add("/RemoveBoundaryAssignment", "t s", [](const OscArguments& a)
    {
        byName(BodySimulation::get().boundaries(), a.text(1), "boundary");
        for (const BodySegment* segment : segments(a, 0)) BodySimulation::get().removeBoundaryAssignment(segment->name(), a.text(1));
    });

    const auto changeRegions = [](const std::vector<Boundary*>& pBoundaries, const std::function<void(VisualBoundary&)>& pChange)
    {
        // a new boundary is not visible yet
        BodyVisualization::get().updateBoundaries();
        for (const Boundary* boundary : pBoundaries) pChange(*BodyVisualization::get().visualBoundary(boundary->name()));
    };
    add("/SetBoundaryRegionColor", "f4", [changeRegions](const OscArguments& a)
    {
        changeRegions(BodySimulation::get().boundaries(), [&](VisualBoundary& pBoundary) { pBoundary.setRegionColor(color(a, 0)); });
    });
    add("/SetBoundaryRegionColor", "t f4", [changeRegions](const OscArguments& a)
    {
        changeRegions(boundaries(a, 0), [&](VisualBoundary& pBoundary) { pBoundary.setRegionColor(color(a, 1)); });
    });
    add("/SetBoundaryRegionVisibility", "i", [changeRegions](const OscArguments& a)
    {
        changeRegions(BodySimulation::get().boundaries(), [&](VisualBoundary& pBoundary) { pBoundary.setRegionVisible(a.flag(0)); });
    });
    add("/SetBoundaryRegionVisibility", "t i", [changeRegions](const OscArguments& a)
    {
        changeRegions(boundaries(a, 0), [&](VisualBoundary& pBoundary) { pBoundary.setRegionVisible(a.flag(1)); });
    });
}

void
ControlListener::addSkeletonCommands()
{
    const auto tracker = [this](const OscArguments& a) -> SkeletonTrackerSettings&
    {
        SkeletonTrackerSettings* settings = mSkeletonTracker.settings(a.integer(0));
        if (settings == nullptr) throw OscException("there is no skeleton tracker " + std::to_string(a.integer(0)));
        return *settings;
    };
    add("/SetSkeletonTrackerActive", "i i", [tracker](const OscArguments& a) { tracker(a).mActive = a.flag(1); });
    add("/SetSkeletonTrackerPositionOffset", "i f3", [tracker](const OscArguments& a) { tracker(a).mPositionOffset = a.vector<3>(1); });
    add("/SetSkeletonTrackerPositionScale", "i f3", [tracker](const OscArguments& a) { tracker(a).mPositionScale = a.vector<3>(1); });
    add("/SetSkeletonXYFlipped", "i i", [tracker](const OscArguments& a) { tracker(a).mXYFlipped = a.flag(1); });

    add("/SetSkeletonFormat", "i s", [this, tracker](const OscArguments& a) // tracker, file or name
    {
        tracker(a);
        setSkeletonFormat(a.integer(0), a.text(1));
    });

    // the skeleton can be added later, or get the format of its tracker when it moves
    const auto joint = [this](const OscArguments& a, size_t pIndex)
    {
        const std::string& name = a.text(pIndex);
        const Skeleton* skeleton = BodySimulation::get().skeleton(a.integer(3));
        if (!mSkeletonTracker.hasJoint(name) && (skeleton == nullptr || skeleton->format()->findJoint(name) < 0)) throw OscException("there is no joint '" + name + "'");
        return name;
    };
    const auto addPoint = [joint](const OscArguments& a) // name, segment, mass point, skeleton, joint
    {
        const std::string target = joint(a, 4);
        requirePoint(*byName(BodySimulation::get().bodySegments(), a.text(1), "body segment"), a.integer(2));
        requireRange(a.integer(3), 0, 99, "the skeleton");

        delete BodySimulation::get().skeletonAttachment(a.text(0));
        new SkeletonAttachment(a.text(0), a.text(1), a.integer(2), a.integer(3), target);
    };
    const auto addSpring = [joint](const OscArguments& a) // name, segment, spring, skeleton, joint 1, joint 2, offset, mirrored
    {
        const std::string joint1 = joint(a, 4);
        const std::string joint2 = joint(a, 5);
        const BodySegment* segment = byName(BodySimulation::get().bodySegments(), a.text(1), "body segment");
        requirePoint(*segment, a.integer(2));
        requirePoint(*segment, a.integer(2) + 1);
        requireRange(a.integer(3), 0, 99, "the skeleton");

        delete BodySimulation::get().skeletonAttachment(a.text(0));
        new SkeletonAttachment(a.text(0), a.text(1), a.integer(2), a.integer(3), joint1, joint2, a.number(6), a.flag(7));
    };
    add("/AddSkeletonAttachment", "s s i i s", addPoint);
    add("/AddSkeletonAttachment", "s s i i s f", [addPoint](const OscArguments& a) { requireImmediate(a.number(5)); addPoint(a); });
    add("/AddSkeletonAttachment", "s s i i s s f i", addSpring);
    add("/AddSkeletonAttachment", "s s i i s s f i f", [addSpring](const OscArguments& a) { requireImmediate(a.number(8)); addSpring(a); });

    const auto attachments = [](const OscArguments& a) { return select(BodySimulation::get().skeletonAttachments(), a, 0, "skeleton attachment"); };
    add("/SetSkeletonAttachmentOffset", "t f", [attachments](const OscArguments& a)
    {
        for (SkeletonAttachment* attachment : attachments(a)) attachment->setOffset(a.number(1));
    });
    add("/RemoveSkeletonAttachment", "t", [attachments](const OscArguments& a) { remove(attachments(a)); });
}

std::string
ControlListener::saveFileName(const std::string& pFileName) const
{
    const std::string name = pFileName.substr(pFileName.find_last_of("/\\:") + 1); // also works if nothing is found
    const std::string extension = ".json";
    if (name.size() <= extension.size() || name.compare(name.size() - extension.size(), extension.size(), extension) != 0) throw OscException("the file name must end with .json");

    return mConfigFolder + "/saved/" + name;
}

std::string
ControlListener::loadFileName(const std::string& pFileName) const
{
    const std::string name = pFileName.substr(pFileName.find_last_of("/\\:") + 1);
    const std::vector<std::string> candidates = { mConfigFolder + "/" + pFileName, pFileName, mConfigFolder + "/saved/" + name, mConfigFolder + "/creatures/" + name, mConfigFolder + "/simulations/" + name, mConfigFolder + "/visualizations/" + name };

    for (const std::string& candidate : candidates)
    {
        if (std::ifstream(candidate).good()) return candidate;
    }

    throw OscException("the file " + pFileName + " was not found");
}

void
ControlListener::setSkeletonFormat(int pTrackerId, const std::string& pName)
{
    mSkeletonTracker.setFormat(pTrackerId, SkeletonFormat::load(formatFileName(pName)));
}

void
ControlListener::restore(FileKind pKind, const std::string& pFileName, const std::function<void(const std::string&)>& pRestore)
{
    std::set<std::string> oldSegments;
    for (const BodySegment* segment : BodySimulation::get().bodySegments()) oldSegments.insert(segment->name());

    const std::string fileName = loadFileName(pFileName);
    pRestore(fileName);
    if (!mRestored) return;

    std::vector<std::string> newSegments;
    for (const BodySegment* segment : BodySimulation::get().bodySegments())
    {
        if (oldSegments.count(segment->name()) == 0) newSegments.push_back(segment->name());
    }
    mRestored(pKind, fileName, newSegments);
}

std::string
ControlListener::formatFileName(const std::string& pName) const
{
    for (const std::string& folder : { mConfigFolder + "/skeleton/", std::string() })
    {
        for (const char* ending : { "", ".json", "_config.json" })
        {
            const std::string fileName = folder + pName + ending;
            if (std::ifstream(fileName).good()) return fileName;
        }
    }

    throw OscException("the skeleton format " + pName + " was not found");
}

void
ControlListener::addFileCommands()
{
    add("/SaveSimulation", "s", [this](const OscArguments& a) { SerializeTools::get().saveSimulation(saveFileName(a.text(0))); });
    add("/RestoreSimulation", "s", [this](const OscArguments& a)
    {
        restore(FileKind::Simulation, a.text(0), [](const std::string& pFile) { SerializeTools::get().restoreSimulation(pFile); });
    });
    add("/SaveCreature", "s s", [this](const OscArguments& a) // a segment of the creature, file
    {
        byName(BodySimulation::get().bodySegments(), a.text(0), "body segment");
        SerializeTools::get().saveCreature(a.text(0), saveFileName(a.text(1)));
    });
    add("/RestoreCreature", "s f3 f3 s", [this](const OscArguments& a) // name, position, direction, file
    {
        restore(FileKind::Creature, a.text(3), [&](const std::string& pFile) { SerializeTools::get().restoreCreature(pFile, a.text(0), a.vector<3>(1), a.vector<3>(2), 1.0f); });
    });
    add("/RestoreCreature", "s f3 f3 f s", [this](const OscArguments& a) // name, position, direction, scale, file
    {
        restore(FileKind::Creature, a.text(4), [&](const std::string& pFile) { SerializeTools::get().restoreCreature(pFile, a.text(0), a.vector<3>(1), a.vector<3>(2), a.number(3)); });
    });

    // values of a creature that can be transferred to another one
    add("/StoreCreatureSettings", "s s", [this](const OscArguments& a) { CreatureSettingsManager::get().store(a.text(0), loadFileName(a.text(1))); });
    add("/ApplyCreatureSettings", "s s", [](const OscArguments& a) { CreatureSettingsManager::get().apply(a.text(0), a.text(1)); });
    add("/ApplyCreatureSettings", "s s f", [](const OscArguments& a) { CreatureSettingsManager::get().apply(a.text(0), a.text(1), a.number(2)); });
    add("/ApplyCreatureSettings", "s s s f", [](const OscArguments& a) { CreatureSettingsManager::get().apply(a.text(0), a.text(1), a.text(2), a.number(3)); });
    add("/StoreCreatureData", "s", [](const OscArguments&) {}); // the original software had to prepare a creature for this

    add("/SaveVisualization", "s", [this](const OscArguments& a)
    {
        if (!mGatherSettings) throw OscException("nothing is drawn");
        SerializeTools::get().saveVisualization(saveFileName(a.text(0)), mGatherSettings());
    });
    add("/RestoreVisualization", "s", [this](const OscArguments& a)
    {
        restore(FileKind::Visualization, a.text(0), [this](const std::string& pFile)
        {
            changeSettings([&](RenderSettings& pSettings)
            {
                const RenderSettings settings = SerializeTools::get().restoreVisualization(pFile);
                const LightSettings light = pSettings.mLight; // not part of these files
                pSettings = settings;
                pSettings.mLight = light;
            });
        });
    });
}

void
ControlListener::addSceneCommands()
{
    const auto selectState = [this](const std::string& pScene, const std::string& pState)
    {
        if (!mSelectSceneState) throw OscException("there are no scenes");
        mSelectSceneState(pScene, pState);
    };

    add("/SelectScene", "s", [this](const OscArguments& a)
    {
        if (!mSelectScene) throw OscException("there are no scenes");
        mSelectScene(a.text(0));
    });
    add("/SelectSceneState", "s", [selectState](const OscArguments& a) { selectState("", a.text(0)); });
    add("/SelectSceneState", "s s", [selectState](const OscArguments& a) { selectState(a.text(0), a.text(1)); });

    add("/NewScene", "", [this](const OscArguments&)
    {
        if (!mNewScene) throw OscException("scenes are not available");
        mNewScene();
    });
    add("/SaveScene", "s", [this](const OscArguments& a)
    {
        if (!mSaveScene) throw OscException("scenes can't be saved");
        mSaveScene(a.text(0));
    });

    // scene and fade time can be left out
    const auto saveState = [this](const std::string& pScene, const std::string& pState, float pFadeTime)
    {
        if (!mSaveSceneState) throw OscException("scenes can't be saved");
        mSaveSceneState(pScene, pState, pFadeTime);
    };
    add("/SaveSceneState", "s", [saveState](const OscArguments& a) { saveState("", a.text(0), 0.0f); });
    add("/SaveSceneState", "s f", [saveState](const OscArguments& a) { saveState("", a.text(0), a.number(1)); });
    add("/SaveSceneState", "s s", [saveState](const OscArguments& a) { saveState(a.text(0), a.text(1), 0.0f); });
    add("/SaveSceneState", "s s f", [saveState](const OscArguments& a) { saveState(a.text(0), a.text(1), a.number(2)); });
}

void
ControlListener::addSenderCommands()
{
    // sender, object. What is removed doesn't have to exist any more.
    add("/RegisterBodySegment", "s t", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 1)) mSender.registerSegment(a.text(0), segment->name());
    });
    add("/DeregisterBodySegment", "s t", [this](const OscArguments& a)
    {
        if (a.isText(1) && !isPattern(a.text(1))) mSender.deregisterSegment(a.text(0), a.text(1));
        else for (const BodySegment* segment : segments(a, 1)) mSender.deregisterSegment(a.text(0), segment->name());
    });
    add("/RegisterNeuron", "s t", [this](const OscArguments& a)
    {
        for (const Neuron* neuron : neurons(a, 1)) mSender.registerNeuron(a.text(0), neuron->name());
    });
    add("/DeregisterNeuron", "s t", [this](const OscArguments& a)
    {
        if (a.isText(1) && !isPattern(a.text(1))) mSender.deregisterNeuron(a.text(0), a.text(1));
        else for (const Neuron* neuron : neurons(a, 1)) mSender.deregisterNeuron(a.text(0), neuron->name());
    });

    // sender, segment, boundary
    add("/RegisterCollisions", "s t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 1)) mSender.registerCollisions(a.text(0), segment->name(), a.text(2));
    });
    add("/RegisterRepulsions", "s t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 1)) mSender.registerRepulsions(a.text(0), segment->name(), a.text(2));
    });
    add("/DeregisterCollisions", "s t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 1)) mSender.deregisterCollisions(a.text(0), segment->name(), a.text(2));
    });
    add("/DeregisterRepulsions", "s t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 1)) mSender.deregisterRepulsions(a.text(0), segment->name(), a.text(2));
    });
    // for all senders
    add("/DeregisterCollisions", "t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 0)) mSender.deregisterCollisions("", segment->name(), a.text(1));
    });
    add("/DeregisterRepulsions", "t s", [this](const OscArguments& a)
    {
        for (const BodySegment* segment : segments(a, 0)) mSender.deregisterRepulsions("", segment->name(), a.text(1));
    });
}

void
ControlListener::changeSettings(const std::function<void(RenderSettings&)>& pChange)
{
    if (!mGatherSettings || !mApplySettings) throw OscException("nothing is drawn");

    RenderSettings settings = mGatherSettings();
    pChange(settings);
    mApplySettings(settings);
}

void
ControlListener::addRenderCommands()
{
    const auto addSetting = [this](const std::string& pAddress, const std::function<float&(RenderSettings&)>& pSetting)
    {
        add(pAddress, "f", [this, pSetting](const OscArguments& a)
        {
            changeSettings([&](RenderSettings& pSettings) { pSetting(pSettings) = a.number(0); });
        });
    };

    // "Hr" is the sharp picture, "BlurLr" the glow
    addSetting("/HrSurfaceScale", [](RenderSettings& s) -> float& { return s.mGlow.mSurfaceScale; });
    addSetting("/HrTransWireScale", [](RenderSettings& s) -> float& { return s.mGlow.mTransWireScale; });
    addSetting("/HrLongWireScale", [](RenderSettings& s) -> float& { return s.mGlow.mLongWireScale; });
    addSetting("/HRLineWidthScale", [](RenderSettings& s) -> float& { return s.mGlow.mLineWidthScale; });
    addSetting("/BlurLrSurfaceScale", [](RenderSettings& s) -> float& { return s.mGlow.mBlurSurfaceScale; });
    addSetting("/BlurLrTransWireScale", [](RenderSettings& s) -> float& { return s.mGlow.mBlurTransWireScale; });
    addSetting("/BlurLrLongWireScale", [](RenderSettings& s) -> float& { return s.mGlow.mBlurLongWireScale; });
    addSetting("/LRLineWidthScale", [](RenderSettings& s) -> float& { return s.mGlow.mBlurLineWidthScale; });
    addSetting("/FinalScale", [](RenderSettings& s) -> float& { return s.mGlow.mFinalScale; });
    addSetting("/SegmentLineWidth", [](RenderSettings& s) -> float& { return s.mSegmentLineWidth; });
    addSetting("/WingLineWidth", [](RenderSettings& s) -> float& { return s.mWingLineWidth; });
    addSetting("/SetLightDiffuseScale", [](RenderSettings& s) -> float& { return s.mLight.mDiffuseScale; });
    addSetting("/SetLightAmbientScale", [](RenderSettings& s) -> float& { return s.mLight.mAmbientScale; });
    addSetting("/SetLightSpecularScale", [](RenderSettings& s) -> float& { return s.mLight.mSpecularScale; });
    addSetting("/SetLightSpecularPow", [](RenderSettings& s) -> float& { return s.mLight.mSpecularPow; });

    add("/SetLightPos", "f3", [this](const OscArguments& a)
    {
        changeSettings([&](RenderSettings& pSettings) { pSettings.mLight.mPosition = a.vector<3>(0); });
    });
    add("/SetBGColor", "f4", [this](const OscArguments& a)
    {
        changeSettings([&](RenderSettings& pSettings) { std::copy_n(color(a, 0).begin(), 3, pSettings.mBackground.begin()); });
    });
    add("/SetSegmentImageIndex", "i", [this](const OscArguments& a)
    {
        changeSettings([&](RenderSettings& pSettings) { pSettings.mSegmentImages.mSelectedIndex = a.integer(0); });
    });
    add("/SetWingImageIndex", "i", [this](const OscArguments& a)
    {
        changeSettings([&](RenderSettings& pSettings) { pSettings.mWingImages.mSelectedIndex = a.integer(0); });
    });
    add("/ToggleRenderSkeletons", "", [this](const OscArguments&)
    {
        changeSettings([](RenderSettings& pSettings) { pSettings.mShowSkeletons = !pSettings.mShowSkeletons; });
    });
    add("/ToggleRenderBoundaries", "", [this](const OscArguments&)
    {
        changeSettings([](RenderSettings& pSettings) { pSettings.mShowBoundaries = !pSettings.mShowBoundaries; });
    });
}

void
ControlListener::addStyleCommands()
{
    using Change = std::function<void(VisualStyle&, const OscArguments&)>;

    // The value comes first, then the segment. As in the original software, segments that are added later
    // also get the new value.
    const auto addSegmentStyle = [this](const std::string& pName, const std::string& pType, const Change& pChange)
    {
        add("/Segment" + pName, pType + " t", [pChange](const OscArguments& a)
        {
            BodyVisualization& visualization = BodyVisualization::get();
            const std::vector<BodySegment*> selected = segments(a, 1);
            visualization.update(); // a new segment is not visible yet
            for (const BodySegment* segment : selected) pChange(visualization.visualBodySegment(segment->name())->style(), a);
            pChange(visualization.defaultSegmentStyle(), a);
        });
    };

    // The same for wings. They are selected by index, by a pattern for one of their segments, or by the
    // names of all their segments.
    const auto addWingStyle = [this](const std::string& pName, const std::string& pType, const Change& pChange)
    {
        add("/Wing" + pName, pType + " i", [pChange](const OscArguments& a)
        {
            BodyVisualization& visualization = BodyVisualization::get();
            const int wingCount = static_cast<int>(visualization.visualBodyWings().size());
            const int index = a.integer(1);
            if (index >= wingCount) throw OscException("there is no wing " + std::to_string(index));

            for (int wI = 0; wI < wingCount; ++wI)
            {
                if (index < 0 || index == wI) pChange(visualization.visualBodyWings()[wI]->style(), a);
            }
            pChange(visualization.defaultWingStyle(), a);
        });
        add("/Wing" + pName, pType + " s*", [pChange](const OscArguments& a)
        {
            BodyVisualization& visualization = BodyVisualization::get();
            const std::vector<std::string> names = a.texts(1);
            std::vector<VisualBodyWing*> wings;
            if (names.size() == 1 && isPattern(names[0]))
            {
                pattern(names[0]); // throws if it is not valid
                wings = visualization.visualBodyWings(names[0].substr(sPatternPrefix.size()));
            }
            else
            {
                wings.push_back(visualization.visualBodyWing(names));
                if (wings[0] == nullptr) throw OscException("there is no such wing");
            }

            for (VisualBodyWing* wing : wings) pChange(wing->style(), a);
            pChange(visualization.defaultWingStyle(), a);
        });
    };

    const std::vector<std::pair<std::pair<std::string, std::string>, Change>> changes = {
        { { "Color", "f4" }, [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mColor = color(a, 0); } },
        { { "TextureOffset", "f2" }, [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mTextureOffset = a.vector<2>(0); } },
        { { "TextureScale", "f2" }, [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mTextureScale = a.vector<2>(0); } },
        { { "TextureColorScale", "f" }, [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mTextureColorScale = a.number(0); } },
        { { "TextureAlphaScale", "f" }, [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mTextureAlphaScale = a.number(0); } } };
    for (const auto& change : changes)
    {
        addSegmentStyle(change.first.first, change.first.second, change.second);
        addWingStyle(change.first.first, change.first.second, change.second);
    }
    addSegmentStyle("WidthScale", "f", [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mWidthScale = a.number(0); });
    addSegmentStyle("TwistStripeScale", "f", [](VisualStyle& pStyle, const OscArguments& a) { pStyle.mTwistStripeScale = a.number(0); });

    const auto wingSegments = [](const OscArguments& a)
    {
        std::vector<BodySegment*> result;
        for (const std::string& name : a.texts(0)) result.push_back(byName(BodySimulation::get().bodySegments(), name, "body segment"));
        return result;
    };
    add("/AddWing", "s*", [wingSegments](const OscArguments& a)
    {
        if (BodyVisualization::get().addWing(wingSegments(a)) == nullptr) throw OscException("a wing needs at least two body segments");
    });
    add("/RemoveWing", "s*", [wingSegments](const OscArguments& a) { BodyVisualization::get().removeWing(wingSegments(a)); });
}

void
ControlListener::addUnsupportedCommands()
{
    const std::vector<std::string> later = {
        "/SetContourTrackerActive", "/SetContourTrackerPositionOffset", "/SetContourTrackerPositionScale", "/SetContourTrackerXYFlipped", "/SetContourTrackerBoundaryOffset",
        "/AddSkeletonTraceControl", "/RemoveSkeletonTraceControl",
        "/ViewScale", "/ViewTranslation", "/SetVisPerspective", "/SetVisTranslation", "/SetVisOrientation" };
    const std::vector<std::string> never = {
        "/LrSurfaceScale", "/LrTransWireScale", "/LrLongWireScale", "/BlurHrSurfaceScale", "/BlurHrTransWireScale", "/BlurHrLongWireScale" };

    for (const auto& names : { std::make_pair(later, "not supported yet"), std::make_pair(never, "has no effect, because the picture is not drawn in a second resolution any more") })
    {
        for (const std::string& name : names.first) mUnsupportedCommands[name] = names.second;
    }
}
