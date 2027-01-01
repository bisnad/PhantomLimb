/** \file memory_leak_checker.cpp
*/

#include "memory_leak_checker.h"

using namespace iso;

MemoryLeakChecker::MemoryLeakChecker()
: mCheckingStarted( false )
{}

MemoryLeakChecker::~MemoryLeakChecker()
{}

void
MemoryLeakChecker::startChecking()
{
    mCheckingStarted = true;
}

void
MemoryLeakChecker::addAddress( int pAddress, const base::String& pString )
{
    if(mCheckingStarted == false ) return;
    
    if( mPointerMap.contains(pAddress) == true )
    {
        std::cout << "ALARM: failed to store address " << pAddress << " name : " << pString.toStdString() << " already registered name : " << mPointerMap.value(pAddress).toStdString() << "\n";
    }
    else
    {
        mPointerMap.insert(pAddress, pString);
    }
}

void
MemoryLeakChecker::removeAddress( int pAddress, const base::String& pString )
{
    if(mCheckingStarted == false ) return;
    
    if( mPointerMap.contains(pAddress) == false )
    {
        std::cout << "ALARM: failed to remove address " << pAddress << " name : " << pString.toStdString() << " address not registered\n";
    }
    else
    {
        mPointerMap.remove(pAddress);
    }
}

void
MemoryLeakChecker::reportAddresses()
{
    std::cout << "stored addresses:\n";
    
    QHashIterator<int, base::String> iter(mPointerMap);
    while (iter.hasNext())
    {
        iter.next();
        std::cout << " addr " << iter.key() << " : " << iter.value().toStdString() << "\n";
    }
}
