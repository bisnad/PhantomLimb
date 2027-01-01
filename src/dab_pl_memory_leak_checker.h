/** \file dab_pl_memory_leak_checker.h
*/

#ifndef _dab_pl_memory_leak_checker_h_
#define _dab_pl_memory_leak_checker_h_

#include <iostream>
#include <string>
#include <map>
#include "dab_singleton.h"

namespace dab
{

namespace pl
{

class MemoryLeakChecker : public Singleton<MemoryLeakChecker>
{
public:
    MemoryLeakChecker();
    ~MemoryLeakChecker();

    void startChecking();
    void addAddress(void* pAddress, const std::string& pString);
    void removeAddress(void* pAddress, const std::string& pString);
    void reportAddresses();

protected:
    bool mCheckingStarted;
    std::map< void*, std::string > mPointerMap;
};

};

};

#endif
