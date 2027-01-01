/** \file dab_pl_simulation_sender.h
*/

#pragma once

#include "dab_pl_osc_message.h"
#include "dab_pl_sim_contact_listener.h"

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace dab
{

namespace pl
{

/// Sends the state of the simulation to other programs, for example to create sound.
///
/// There can be several destinations, which are called senders as in the original software. Each one only
/// gets what is registered for it:
///
/// - Body segments: "/name", followed by x, y and z of each mass point. If the segment is assigned to a
///   boundary, x and y are between 0 and 1 within the rectangle around the first one.
/// - Neurons: "/name", activity
/// - Collisions: "/Collision", segment, mass point index, boundary, position
/// - Repulsions: "/Repulsion", segment, mass point index, boundary, position, force
///
/// A mass point that touches a boundary is only reported once each time send() is called.
class SimulationSender : public ContactListener
{
public:
    using SendFunction = std::function<void(const OscMessage&)>;

    /// Becomes the contact listener of the BodySimulation.
    SimulationSender();
    ~SimulationSender();

    SimulationSender(const SimulationSender& pSender) = delete;
    SimulationSender& operator=(const SimulationSender& pSender) = delete;

    /// An existing sender with the same name is replaced, but keeps what is registered. Throws an
    /// OscException if the host or port can't be used.
    void addSender(const std::string& pName, const std::string& pHost, int pPort);
    void addSender(const std::string& pName, const SendFunction& pFunction);
    void removeSender(const std::string& pName);

    // These functions throw an OscException if there is no such sender. To deregister something from all
    // senders, use an empty name. Objects that don't exist any more are deregistered automatically.

    void registerSegment(const std::string& pSender, const std::string& pSegment);
    void deregisterSegment(const std::string& pSender, const std::string& pSegment);
    void registerNeuron(const std::string& pSender, const std::string& pNeuron);
    void deregisterNeuron(const std::string& pSender, const std::string& pNeuron);
    void registerCollisions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary);
    void deregisterCollisions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary);
    void registerRepulsions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary);
    void deregisterRepulsions(const std::string& pSender, const std::string& pSegment, const std::string& pBoundary);

    void onCollision(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition) override;
    void onRepulsion(const BodySegment& pSegment, unsigned int pPointIndex, const Boundary& pBoundary, const Vectorf<3>& pPosition, const Vectorf<3>& pForce) override;

    /// Call this after each simulation step.
    void send();

protected:
    using Contact = std::pair<std::string, std::string>; ///< segment and boundary

    struct Output
    {
        std::string mName;
        SendFunction mFunction;
        std::vector<std::string> mSegments;
        std::vector<std::string> mNeurons;
        std::vector<Contact> mCollisions;
        std::vector<Contact> mRepulsions;
        std::vector<OscMessage> mCollisionMessages;
        std::vector<OscMessage> mRepulsionMessages;
    };

    Output& output(const std::string& pName);
    template<typename Type> void add(std::vector<Type> Output::* pList, const std::string& pSender, const Type& pObject);
    template<typename Type> void remove(std::vector<Type> Output::* pList, const std::string& pSender, const Type& pObject);

    static OscMessage segmentMessage(const BodySegment& pSegment);
    static void addContact(std::vector<OscMessage>& pMessages, const OscMessage& pMessage);

    std::vector<Output> mOutputs;
};

} // namespace pl

} // namespace dab
