/** \file dab_pl_osc_sender.h
*/

#pragma once

#include "dab_pl_osc_message.h"

#include <memory>
#include <string>

namespace dab
{

namespace pl
{

/// Sends messages over the network (UDP). Nobody notices if they don't arrive.
class OscSender
{
public:
    /// pHost is an address such as "127.0.0.1", or a name. Throws an OscException if it can't be used.
    OscSender(const std::string& pHost, int pPort);
    ~OscSender();

    OscSender(const OscSender& pSender) = delete;
    OscSender& operator=(const OscSender& pSender) = delete;

    void send(const OscMessage& pMessage);

protected:
    class Connection;

    std::unique_ptr<Connection> mConnection;
};

} // namespace pl

} // namespace dab
