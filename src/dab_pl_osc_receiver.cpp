/** \file dab_pl_osc_receiver.cpp
*/

#include "dab_pl_osc_receiver.h"

#include "ip/PacketListener.h"
#include "ip/UdpSocket.h"

#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <thread>

using namespace dab;
using namespace dab::pl;

namespace
{

const size_t sMaxMessageCount = 20000;

} // namespace

class OscReceiver::Connection : public osc::PacketListener
{
public:
    Connection(int pPort, bool pLocalOnly)
    : mSocket(pLocalOnly ? osc::IpEndpointName(127, 0, 0, 1, pPort) : osc::IpEndpointName(pPort), this)
    , mFinished(false)
    , mThread([this] { run(); })
    {}

    ~Connection()
    {
        // a single call would have no effect if the thread has not started to listen yet
        while (!mFinished)
        {
            mSocket.AsynchronousBreak();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        mThread.join();
    }

    void
    ProcessPacket(const char* pData, int pSize, const osc::IpEndpointName&) override
    {
        try
        {
            const std::vector<OscMessage> messages = OscMessage::parse(pData, pSize);

            std::lock_guard<std::mutex> lock(mMutex);
            mMessages.insert(mMessages.end(), messages.begin(), messages.end());
            while (mMessages.size() > sMaxMessageCount) mMessages.pop_front();
        }
        catch (const std::exception& exception)
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mError = exception.what();
        }
    }

    std::mutex mMutex; ///< for the messages and the error
    std::deque<OscMessage> mMessages;
    std::string mError;

protected:
    void
    run()
    {
        try
        {
            mSocket.Run();
        }
        catch (const std::exception& exception)
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mError = exception.what();
        }
        mFinished = true;
    }

    osc::UdpListeningReceiveSocket mSocket;
    std::atomic<bool> mFinished;
    std::thread mThread; ///< the last member, because it uses the others
};

OscReceiver::OscReceiver(int pPort, bool pLocalOnly)
: mPort(pPort)
{
    if (pPort < 1 || pPort > 65535) throw OscException(std::to_string(pPort) + " is not a valid port");

    try
    {
        mConnection.reset(new Connection(pPort, pLocalOnly));
    }
    catch (const std::runtime_error&)
    {
        throw OscException("port " + std::to_string(pPort) + " can't be opened. Is it used by another program?");
    }
}

OscReceiver::~OscReceiver()
{}

std::vector<OscMessage>
OscReceiver::messages()
{
    std::lock_guard<std::mutex> lock(mConnection->mMutex);
    std::vector<OscMessage> result(mConnection->mMessages.begin(), mConnection->mMessages.end());
    mConnection->mMessages.clear();
    return result;
}

std::string
OscReceiver::error()
{
    std::lock_guard<std::mutex> lock(mConnection->mMutex);
    std::string result;
    result.swap(mConnection->mError);
    return result;
}
