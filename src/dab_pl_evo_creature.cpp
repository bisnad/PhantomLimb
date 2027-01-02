/** \file dab_pl_evo_creature.cpp
*/

#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_motor_neuron.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_sensor_neuron.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <set>

using namespace dab;
using namespace dab::pl;

namespace
{

const float sMinLength = 1e-6f;

std::string
prefix(const std::string& pName)
{
    return pName.substr(0, pName.find('_') + 1); // empty if there is no "_"
}

} // namespace

Creature::Creature(const std::string& pSegmentName)
: mCenter(Vectorf<3>::Zero())
, mFlat(true)
{
    const BodySegment* segment = BodySimulation::get().bodySegment(pSegmentName);
    if (segment == nullptr) throw EvolutionException("there is no body segment " + pSegmentName);

    const BodyNode* root = segment->node();
    while (root->previousNode() != nullptr) root = root->previousNode();

    size_t springCount = 0;
    const std::function<void(const BodyNode*)> addShapes = [&](const BodyNode* pNode)
    {
        const BodySegment* nodeSegment = pNode->bodySegment();
        SegmentShape shape;
        shape.mName = nodeSegment->name();
        for (const DirSpring* spring : nodeSegment->springs())
        {
            const AngleSpring* angleSpring = dynamic_cast<const AngleSpring*>(spring);
            shape.mSprings.push_back({ spring->length(), spring->restLength(), spring->restDir(), angleSpring != nullptr ? angleSpring->restAngles() : Vectorf<3>(Vectorf<3>::Zero()), spring->frame().col(1) });
        }
        for (size_t pI = 0; !shape.mSprings.empty() && pI <= shape.mSprings.size(); ++pI) shape.mPositions.push_back(nodeSegment->massPoint(static_cast<unsigned int>(pI))->position());
        springCount += shape.mSprings.size();
        mShapes.push_back(shape);

        for (const BodyNode* node : pNode->nextNodes()) addShapes(node);
    };
    addShapes(root);

    if (springCount == 0) throw EvolutionException("body segment " + pSegmentName + " has no springs");

    mNamePrefix = prefix(mShapes.front().mName);
    for (const SegmentShape& shape : mShapes)
    {
        if (findSegment(shape) == nullptr) throw EvolutionException("there are several body segments with the name " + shape.mName);
        if (prefix(shape.mName) != prefix(mShapes.front().mName)) mNamePrefix.clear();
        for (const Vectorf<3>& position : shape.mPositions) mFlat = mFlat && std::abs(position.z() - mShapes.front().mPositions.front().z()) < 1e-5f;
    }

    if (mNamePrefix.empty()) mNamePrefix = mShapes.front().mName + "_";

    mCenter = center();
}

BodySegment*
Creature::findSegment(const SegmentShape& pShape) const
{
    BodySegment* segment = BodySimulation::get().bodySegment(pShape.mName);
    return segment != nullptr && segment->springs().size() == pShape.mSprings.size() ? segment : nullptr;
}

bool
Creature::exists() const
{
    return std::all_of(mShapes.begin(), mShapes.end(), [this](const SegmentShape& pShape) { return findSegment(pShape) != nullptr; });
}

// parts of the creature

std::vector<BodySegment*>
Creature::segments() const
{
    std::vector<BodySegment*> segments;
    for (const SegmentShape& shape : mShapes)
    {
        segments.push_back(findSegment(shape));
        if (segments.back() == nullptr) throw EvolutionException("body segment " + shape.mName + " has been changed or removed");
    }

    return segments;
}

std::vector<DirSpring*>
Creature::springs() const
{
    std::vector<DirSpring*> springs;
    for (const BodySegment* segment : segments()) springs.insert(springs.end(), segment->springs().begin(), segment->springs().end());

    return springs;
}

std::vector<MassPoint*>
Creature::massPoints() const
{
    std::vector<MassPoint*> points;
    for (BodySegment* segment : segments())
    {
        // an attached segment shares its first point with the previous one
        const size_t pointCount = segment->springs().empty() ? 0 : segment->springs().size() + 1;
        for (size_t pI = segment->node()->previousNode() == nullptr ? 0 : 1; pI < pointCount; ++pI) points.push_back(segment->massPoint(static_cast<unsigned int>(pI)));
    }

    return points;
}

std::vector<SensorNeuron*>
Creature::sensors() const
{
    std::vector<SensorNeuron*> sensors;
    for (const BodySegment* segment : segments()) sensors.insert(sensors.end(), segment->sensorNeurons().begin(), segment->sensorNeurons().end());

    return sensors;
}

std::vector<MotorNeuron*>
Creature::motors() const
{
    std::vector<MotorNeuron*> motors;
    for (const BodySegment* segment : segments()) motors.insert(motors.end(), segment->motorNeurons().begin(), segment->motorNeurons().end());

    return motors;
}

std::vector<Neuron*>
Creature::neurons() const
{
    std::set<const Neuron*> found;
    std::vector<const Neuron*> unchecked;
    const auto add = [&](const Neuron* pNeuron)
    {
        if (pNeuron != nullptr && !NeuralSimulation::isExternal(pNeuron->name()) && found.insert(pNeuron).second) unchecked.push_back(pNeuron);
    };

    for (const SensorNeuron* sensor : sensors()) add(sensor->neuron());
    for (const MotorNeuron* motor : motors()) add(motor->neuron());

    while (!unchecked.empty())
    {
        const Neuron* neuron = unchecked.back();
        unchecked.pop_back();
        for (const NeuralConnection* connection : neuron->inputConnections()) add(connection->neuron1());
        for (const NeuralConnection* connection : neuron->outputConnections()) add(connection->neuron2());
    }

    std::vector<Neuron*> neurons;
    for (Neuron* neuron : NeuralSimulation::get().neurons())
    {
        if (found.count(neuron) > 0) neurons.push_back(neuron);
    }

    return neurons;
}

std::vector<NeuralConnection*>
Creature::connections() const
{
    const std::vector<Neuron*> ownNeurons = neurons();
    const std::set<const Neuron*> own(ownNeurons.begin(), ownNeurons.end());

    std::vector<NeuralConnection*> connections;
    for (NeuralConnection* connection : NeuralSimulation::get().connections())
    {
        if (own.count(connection->neuron1()) > 0 || own.count(connection->neuron2()) > 0) connections.push_back(connection);
    }

    return connections;
}

void
Creature::removeNetwork() const
{
    for (Neuron* neuron : neurons()) delete neuron;

    // the others were deleted together with their neurons
    for (SensorNeuron* sensor : sensors()) delete sensor;
    for (MotorNeuron* motor : motors()) delete motor;
}

// shape

const Creature::SpringShape&
Creature::springShape(const DirSpring* pSpring) const
{
    for (const SegmentShape& shape : mShapes)
    {
        const BodySegment* segment = findSegment(shape);
        const int index = segment != nullptr ? segment->springIndex(pSpring) : -1;
        if (index >= 0) return shape.mSprings[index];
    }

    throw EvolutionException("a spring is not part of the creature");
}

float
Creature::restLength(const DirSpring* pSpring) const
{
    return std::max(springShape(pSpring).mRestLength, sMinLength);
}

Vectorf<3>
Creature::restAngles(const DirSpring* pSpring) const
{
    return springShape(pSpring).mRestAngles;
}

void
Creature::reset(float pAngle, const Vectorf<3>& pAxis) const
{
    const Vectorf<3> axis = pAxis.norm() > 0.0f ? Vectorf<3>(pAxis.normalized()) : Vectorf<3>(Vectorf<3>::UnitZ());
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(pAngle, axis).toRotationMatrix();
    const std::vector<BodySegment*> bodySegments = segments();

    for (size_t sI = 0; sI < mShapes.size(); ++sI)
    {
        const SegmentShape& shape = mShapes[sI];

        for (size_t pI = 0; pI < shape.mPositions.size(); ++pI)
        {
            MassPoint* point = bodySegments[sI]->massPoint(static_cast<unsigned int>(pI));
            point->setPosition(mCenter + rotation * (shape.mPositions[pI] - mCenter));
            point->setVelocity(Vectorf<3>::Zero());
            point->setForce(Vectorf<3>::Zero());
        }

        for (size_t dI = 0; dI < shape.mSprings.size(); ++dI)
        {
            DirSpring* spring = bodySegments[sI]->springs()[dI];
            const Vectorf<3>& restDir = shape.mSprings[dI].mRestDir;
            spring->setRestLength(shape.mSprings[dI].mRestLength);
            // the other directions are relative to the previous spring
            spring->setRestDir(spring->firstPrevSpring() == nullptr ? Vectorf<3>(rotation * restDir) : restDir);
        }
    }

    SpringSimulation::get().update();

    for (size_t sI = 0; sI < mShapes.size(); ++sI)
    {
        for (size_t dI = 0; dI < mShapes[sI].mSprings.size(); ++dI)
        {
            AngleSpring* spring = dynamic_cast<AngleSpring*>(bodySegments[sI]->springs()[dI]);
            if (spring == nullptr) continue;

            spring->setRestTwist(mShapes[sI].mSprings[dI].mRestAngles[2]); // the other two belong to the rest direction
            spring->setNormal(rotation * mShapes[sI].mSprings[dI].mNormal);
            spring->setRollSpeed(0.0f);
        }
    }

    SpringSimulation::get().update();
}

// state

Vectorf<3>
Creature::center() const
{
    const std::vector<MassPoint*> points = massPoints();
    Vectorf<3> sum = Vectorf<3>::Zero();
    for (const MassPoint* point : points) sum += point->position();

    return sum / static_cast<float>(points.size());
}

Vectorf<3>
Creature::direction() const
{
    const BodySegment* root = segments().front();
    if (root->springs().empty()) return Vectorf<3>::Zero();
    const Vectorf<3> direction = root->massPoint(static_cast<unsigned int>(root->springs().size()))->position() - root->massPoint(0)->position();
    const float length = direction.norm();

    return length > sMinLength ? Vectorf<3>(direction / length) : Vectorf<3>(Vectorf<3>::Zero());
}

float
Creature::speed() const
{
    const std::vector<MassPoint*> points = massPoints();
    float sum = 0.0f;
    for (const MassPoint* point : points) sum += point->velocity().norm();

    return sum / static_cast<float>(points.size());
}

float
Creature::stretch() const
{
    float stretch = 0.0f;
    for (const SegmentShape& shape : mShapes)
    {
        const BodySegment* segment = findSegment(shape);
        if (segment == nullptr) continue;

        for (size_t sI = 0; sI < shape.mSprings.size(); ++sI)
        {
            const DirSpring* spring = segment->springs()[sI];
            const float value = spring->length() / std::max({ shape.mSprings[sI].mLength, shape.mSprings[sI].mRestLength, spring->restLength(), sMinLength });
            if (!(value < std::numeric_limits<float>::max())) return std::numeric_limits<float>::infinity(); // also not a number
            stretch = std::max(stretch, value);
        }
    }

    return stretch;
}
