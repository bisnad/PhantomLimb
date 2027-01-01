/** \file dab_pl_simulation_sender.cpp
*/

#include "dab_pl_simulation_sender.h"
#include "dab_pl_osc_sender.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"

#include <algorithm>
#include <memory>

using namespace dab;
using namespace dab::pl;

namespace
{

void
addVector(const Vectorf<3>& pVector, OscMessage& pMessage)
{
    for (int d = 0; d < 3; ++d) pMessage.mValues.push_back(pVector[d]);
}

OscMessage
contactMessage(const std::string& pAddress, const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition)
{
    OscMessage message(pAddress, { pSegment.name(), static_cast<int>(pPointIndex), pBoundary.name() });
    addVector(pPosition, message);
    return message;
}

} // namespace

SimulationSender::SimulationSender()
{
    BodySimulation::get().setContactListener(this);
}

SimulationSender::~SimulationSender()
{
    if (BodySimulation::get().contactListener() == this) BodySimulation::get().setContactListener(nullptr);
}

void
SimulationSender::addSender(const std::string& pName, const std::string& pHost, int pPort)
{
    const std::shared_ptr<OscSender> sender = std::make_shared<OscSender>(pHost, pPort);
    addSender(pName, [sender](const OscMessage& pMessage) { sender->send(pMessage); });
}

void
SimulationSender::addSender(const std::string& pName, const SendFunction& pFunction)
{
    for (Output& output : mOutputs)
    {
        if (output.mName != pName) continue;

        output.mFunction = pFunction;
        return;
    }

    Output output;
    output.mName = pName;
    output.mFunction = pFunction;
    mOutputs.push_back(output);
}

void
SimulationSender::removeSender(const std::string& pName)
{
    mOutputs.erase(std::remove_if(mOutputs.begin(), mOutputs.end(), [&](const Output& pOutput) { return pOutput.mName == pName; }), mOutputs.end());
}

SimulationSender::Output&
SimulationSender::output(const std::string& pName)
{
    for (Output& output : mOutputs)
    {
        if (output.mName == pName) return output;
    }

    throw OscException("there is no sender '" + pName + "'");
}

template<typename Type>
void
SimulationSender::add(std::vector<Type> Output::* pList, const std::string& pSender, const Type& pObject)
{
    std::vector<Type>& list = output(pSender).*pList;
    if (std::find(list.begin(), list.end(), pObject) == list.end()) list.push_back(pObject);
}

template<typename Type>
void
SimulationSender::remove(std::vector<Type> Output::* pList, const std::string& pSender, const Type& pObject)
{
    if (!pSender.empty()) output(pSender);

    for (Output& output : mOutputs)
    {
        if (!pSender.empty() && output.mName != pSender) continue;

        std::vector<Type>& list = output.*pList;
        list.erase(std::remove(list.begin(), list.end(), pObject), list.end());
    }
}

void
SimulationSender::registerSegment(const std::string& pSender, const std::string& pSegment)
{
    add(&Output::mSegments, pSender, pSegment);
}

void
SimulationSender::deregisterSegment(const std::string& pSender, const std::string& pSegment)
{
    remove(&Output::mSegments, pSender, pSegment);
}

void
SimulationSender::registerNeuron(const std::string& pSender, const std::string& pNeuron)
{
    add(&Output::mNeurons, pSender, pNeuron);
}

void
SimulationSender::deregisterNeuron(const std::string& pSender, const std::string& pNeuron)
{
    remove(&Output::mNeurons, pSender, pNeuron);
}

void
SimulationSender::registerCollisions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary)
{
    add(&Output::mCollisions, pSender, Contact(pSegment, pBoundary));
}

void
SimulationSender::deregisterCollisions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary)
{
    remove(&Output::mCollisions, pSender, Contact(pSegment, pBoundary));
}

void
SimulationSender::registerRepulsions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary)
{
    add(&Output::mRepulsions, pSender, Contact(pSegment, pBoundary));
}

void
SimulationSender::deregisterRepulsions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary)
{
    remove(&Output::mRepulsions, pSender, Contact(pSegment, pBoundary));
}

void
SimulationSender::addContact(std::vector<OscMessage>& pMessages, const OscMessage& pMessage)
{
    for (const OscMessage& message : pMessages)
    {
        // the same segment, mass point and boundary
        if (message.mValues[0].mText == pMessage.mValues[0].mText && message.mValues[1].mInt == pMessage.mValues[1].mInt && message.mValues[2].mText == pMessage.mValues[2].mText) return;
    }

    pMessages.push_back(pMessage);
}

void
SimulationSender::onCollision(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition)
{
    for (Output& output : mOutputs)
    {
        if (std::find(output.mCollisions.begin(), output.mCollisions.end(), Contact(pSegment.name(), pBoundary.name())) == output.mCollisions.end()) continue;

        addContact(output.mCollisionMessages, contactMessage("/Collision", pSegment, pPointIndex, pBoundary, pPosition));
    }
}

void
SimulationSender::onRepulsion(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition, const Vectorf<3>& pForce)
{
    for (Output& output : mOutputs)
    {
        if (std::find(output.mRepulsions.begin(), output.mRepulsions.end(), Contact(pSegment.name(), pBoundary.name())) == output.mRepulsions.end()) continue;

        OscMessage message = contactMessage("/Repulsion", pSegment, pPointIndex, pBoundary, pPosition);
        addVector(pForce, message);
        addContact(output.mRepulsionMessages, message);
    }
}

OscMessage
SimulationSender::segmentMessage(const BodySegment& pSegment)
{
    OscMessage message("/" + pSegment.name());
    if (pSegment.springs().empty()) return message;

    const std::vector<Boundary*> boundaries = BodySimulation::get().segmentBoundaries(pSegment.name());
    const Contour* contour = boundaries.empty() ? nullptr : &boundaries[0]->collisionContour();

    for (unsigned int pI = 0; pI <= pSegment.springs().size(); ++pI)
    {
        Vectorf<3> position = pSegment.massPoint(pI)->position();
        if (contour != nullptr && contour->valid())
        {
            const Vectorf<2> size = contour->max() - contour->min();
            for (int d = 0; d < 2; ++d) position[d] = std::min(std::max((position[d] - contour->min()[d]) / size[d], 0.0f), 1.0f);
        }
        addVector(position, message);
    }

    return message;
}

void
SimulationSender::send()
{
    const BodySimulation& bodySimulation = BodySimulation::get();
    const NeuralSimulation& neuralSimulation = NeuralSimulation::get();

    for (Output& output : mOutputs)
    {
        std::vector<std::string>& segments = output.mSegments;
        segments.erase(std::remove_if(segments.begin(), segments.end(), [&](const std::string& pName) { return bodySimulation.bodySegment(pName) == nullptr; }), segments.end());
        std::vector<std::string>& neurons = output.mNeurons;
        neurons.erase(std::remove_if(neurons.begin(), neurons.end(), [&](const std::string& pName) { return neuralSimulation.neuron(pName) == nullptr; }), neurons.end());

        for (const std::string& name : segments) output.mFunction(segmentMessage(*bodySimulation.bodySegment(name)));
        for (const std::string& name : neurons) output.mFunction(OscMessage("/" + name, { neuralSimulation.neuron(name)->activity() }));
        for (const OscMessage& message : output.mCollisionMessages) output.mFunction(message);
        for (const OscMessage& message : output.mRepulsionMessages) output.mFunction(message);
        output.mCollisionMessages.clear();
        output.mRepulsionMessages.clear();
    }
}
