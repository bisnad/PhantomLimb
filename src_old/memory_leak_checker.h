/** \file memory_leak_checker.h
*/

#ifndef _memory_leak_checker_h_
#define _memory_leak_checker_h_

#include <iostream>
#include <QHash>
#include <iso_data/iso_data_singleton.h>

namespace iso
{

class MemoryLeakChecker : public data::Singleton<MemoryLeakChecker>
{
public:
    MemoryLeakChecker();
    ~MemoryLeakChecker();
    
    void startChecking();
    void addAddress( int pAddress, const base::String& pString );
    void removeAddress( int pAddress, const base::String& pString );
    void reportAddresses();
    
protected:
    bool mCheckingStarted;
    QHash< int, base::String > mPointerMap;
};
    
};

#endif
