/** \file dab_pl_osc_sender.cpp
*/

#include "dab_pl_osc_sender.h"

#include "ip/UdpSocket.h"

using namespace dab;
using namespace dab::pl;

class OscSender::Connection
{
public:
    explicit Connection(const osc::IpEndpointName& pEndpoint)
    : mSocket(pEndpoint)
    {}

    osc::UdpTransmitSocket mSocket;
};

OscSender::OscSender(const std::string& pHost, int pPort)
{
    if (pPort < 1 || pPort > 65535) throw OscException(std::to_string(pPort) + " is not a valid port");

    try
    {
        if (pHost.empty()) throw OscException(""); // would be this computer
        const osc::IpEndpointName endpoint(pHost.c_str(), pPort);
        if (endpoint.address == osc::IpEndpointName::ANY_ADDRESS) throw OscException("");
        mConnection.reset(new Connection(endpoint));
    }
    catch (const std::runtime_error&)
    {
        throw OscException("can't send to " + pHost + ", port " + std::to_string(pPort));
    }
}

OscSender::~OscSender()
{}

void
OscSender::send(const OscMessage& pMessage)
{
    const std::string packet = pMessage.toPacket();
    mConnection->mSocket.Send(packet.data(), packet.size());
}
