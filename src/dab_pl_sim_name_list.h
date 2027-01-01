/** \file dab_pl_sim_name_list.h
*/

#pragma once

#include <algorithm>
#include <regex>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// A list of objects with a name(), in the order in which they were added. It does not own them.
template<typename Type>
class NameList
{
public:
    const std::vector<Type*>& all() const { return mObjects; }

    /// If several objects have the same name, the oldest one is returned. Returns nullptr if there is none.
    Type* find(const std::string& pName) const
    {
        for (Type* object : mObjects)
        {
            if (object->name() == pName) return object;
        }

        return nullptr;
    }

    /// All objects with a name that contains a match of a regular expression.
    /// Returns an empty list if the expression is invalid.
    std::vector<Type*> findAll(const std::string& pNamePattern) const
    {
        std::vector<Type*> result;

        try
        {
            const std::regex pattern(pNamePattern);

            for (Type* object : mObjects)
            {
                if (std::regex_search(object->name(), pattern)) result.push_back(object);
            }
        }
        catch (const std::regex_error&)
        {
            result.clear();
        }

        return result;
    }

    void add(Type* pObject)
    {
        if (std::find(mObjects.begin(), mObjects.end(), pObject) == mObjects.end()) mObjects.push_back(pObject);
    }

    void remove(Type* pObject)
    {
        mObjects.erase(std::remove(mObjects.begin(), mObjects.end(), pObject), mObjects.end());
    }

protected:
    std::vector<Type*> mObjects;
};

} // namespace pl

} // namespace dab
