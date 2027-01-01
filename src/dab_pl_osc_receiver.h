/** \file dab_pl_osc_receiver.h
*/

#pragma once

#include "dab_pl_osc_message.h"

#include <memory>
#include <vector>

namespace dab
{

namespace pl
{

/// Receives messages over the network (UDP).
///
/// They arrive in a thread of their own, but are only passed on when messages() is called. So whoever
/// changes the simulation can do this between two simulation steps.
///
/// Packets can have up to 4098 bytes on Windows.
class OscReceiver
{
public:
    /// Throws an OscException if the port can't be opened, usually because another program uses it.
    /// pLocalOnly: ignores other computers.
    explicit OscReceiver(int pPort, bool pLocalOnly = false);
    ~OscReceiver();

    OscReceiver(const OscReceiver& pReceiver) = delete;
    OscReceiver& operator=(const OscReceiver& pReceiver) = delete;

    int port() const { return mPort; }

    /// Everything that has arrived since the last call. If too much has arrived, the oldest messages are lost.
    std::vector<OscMessage> messages();

    /// The problem with the last damaged packet since the last call, or an empty text.
    std::string error();

protected:
    class Connection;

    int mPort;
    std::unique_ptr<Connection> mConnection;
};

} // namespace pl

} // namespace dab
