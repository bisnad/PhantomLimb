/** \file dab_pl_memory_leak_checker.cpp
*/

#include "dab_pl_memory_leak_checker.h"

using namespace dab;
using namespace dab::pl;

MemoryLeakChecker::MemoryLeakChecker()
    : mCheckingStarted(false)
{}

MemoryLeakChecker::~MemoryLeakChecker()
{}

void
MemoryLeakChecker::startChecking()
{
    mCheckingStarted = true;
}

void
MemoryLeakChecker::addAddress(void* pAddress, const std::string& pString)
{
    if (!mCheckingStarted) return;

    auto it = mPointerMap.find(pAddress);

    if (it != mPointerMap.end())
    {
        std::cout << "ALARM: failed to store address " << pAddress
            << " name : " << pString
            << " already registered name : " << it->second << "\n";
    }
    else
    {
        mPointerMap.emplace(pAddress, pString);
    }
}

void
MemoryLeakChecker::removeAddress(void* pAddress, const std::string& pString)
{
    if (!mCheckingStarted) return;

    if (mPointerMap.find(pAddress) == mPointerMap.end())
    {
        std::cout << "ALARM: failed to remove address " << pAddress
            << " name : " << pString << " address not registered\n";
    }
    else
    {
        mPointerMap.erase(pAddress);
    }
}

void
MemoryLeakChecker::reportAddresses()
{
    std::cout << "stored addresses:\n";

    for (const auto& pair : mPointerMap)
    {
        std::cout << " addr " << pair.first << " : " << pair.second << "\n";
    }
}