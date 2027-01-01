/** \file dab_pl_com_manager.cpp
*/

#include "dab_pl_com_manager.h"

using namespace dab;
using namespace dab::pl;

const int ComManager::sControlPort;
const int ComManager::sSkeletonPort;
const int ComManager::sSendPort;

ComManager::ComManager()
: mControlListener(mSender, mSkeletonTracker)
, mSkeletonsReceived(false)
{}

void
ComManager::listenToCommands(int pPort, bool pLocalOnly)
{
    mControlReceiver.reset(); // the same port can't be opened twice
    mControlReceiver.reset(new OscReceiver(pPort, pLocalOnly));
}

void
ComManager::listenToSkeletons(int pPort, bool pLocalOnly)
{
    mSkeletonReceiver.reset();
    mSkeletonReceiver.reset(new OscReceiver(pPort, pLocalOnly));
}

template<typename Function>
void
ComManager::receive(OscReceiver* pReceiver, Function pFunction)
{
    if (pReceiver == nullptr) return;

    for (const OscMessage& message : pReceiver->messages())
    {
        try
        {
            pFunction(message);
        }
        catch (const OscException& exception)
        {
            if (mErrorFunction) mErrorFunction(exception.what());
        }
    }

    const std::string error = pReceiver->error();
    if (!error.empty() && mErrorFunction) mErrorFunction(error);
}

void
ComManager::update()
{
    receive(mSkeletonReceiver.get(), [this](const OscMessage& pMessage) { updateSkeleton(pMessage); });
    receive(mControlReceiver.get(), [this](const OscMessage& pMessage) { mControlListener.execute(pMessage); });
}

void
ComManager::updateSkeleton(const OscMessage& pMessage)
{
    static const OscSignature visible("i f*");
    static const OscSignature invisible("i");

    OscArguments arguments;
    std::vector<float> coordinates;
    if (visible.match(pMessage, arguments) >= 0) coordinates = arguments.numbers(1);
    else if (invisible.match(pMessage, arguments) < 0) throw OscException(pMessage.mAddress + ": wrong values, expected (i f*) or (i)");

    if (!mSkeletonTracker.receive(pMessage.mAddress, arguments.flag(0), coordinates)) throw OscException(pMessage.mAddress + ": not a valid skeleton. The tracker or the number of values (" + std::to_string(coordinates.size()) + ") is wrong");
    mSkeletonsReceived = true;
}
