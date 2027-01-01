/** \file dab_pl_com_manager.h
*/

#pragma once

#include "dab_pl_control_listener.h"
#include "dab_pl_osc_receiver.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_tracker.h"

#include <functional>
#include <memory>
#include <string>

namespace dab
{

namespace pl
{

/// Connects the simulation with other programs over the network.
///
/// The ports of the original software are 7400 for commands and 7600 for skeletons, and it sent to 57120
/// (SuperCollider).
class ComManager
{
public:
    static const int sControlPort = 7400;
    static const int sSkeletonPort = 7600;
    static const int sSendPort = 57120;

    using ErrorFunction = std::function<void(const std::string&)>;

    ComManager();

    /// Opens a port. An OscException is thrown if this is not possible.
    void listenToCommands(int pPort = sControlPort, bool pLocalOnly = false);
    void listenToSkeletons(int pPort = sSkeletonPort, bool pLocalOnly = false);

    ControlListener& controlListener() { return mControlListener; }
    SkeletonTracker& skeletonTracker() { return mSkeletonTracker; }
    SimulationSender& sender() { return mSender; }

    /// Whether a tracked skeleton has arrived since the beginning.
    bool skeletonsReceived() const { return mSkeletonsReceived; }

    /// Is called for messages that can't be used.
    void setErrorFunction(const ErrorFunction& pErrorFunction) { mErrorFunction = pErrorFunction; }

    /// Executes everything that has arrived. Call this before each simulation step.
    void update();

    /// Call this after each simulation step.
    void send() { mSender.send(); }

    /// pMessage contains 0 or 1, and 45 coordinates. They can be missing if the person is not visible.
    void updateSkeleton(const OscMessage& pMessage);

protected:
    template<typename Function> void receive(OscReceiver* pReceiver, Function pFunction);

    SimulationSender mSender;
    SkeletonTracker mSkeletonTracker;
    ControlListener mControlListener; ///< after the objects it uses
    ErrorFunction mErrorFunction;
    bool mSkeletonsReceived;
    std::unique_ptr<OscReceiver> mControlReceiver;
    std::unique_ptr<OscReceiver> mSkeletonReceiver;
};

} // namespace pl

} // namespace dab
