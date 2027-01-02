/** \file dab_pl_json_reader.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_serialize_exception.h"

// part of openFrameworks, but works without it
#include "json.hpp"

#include <algorithm>
#include <array>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Reads values from a JSON text. Error messages contain the position in the text, such as
/// "SpringSystem.Springs[3].Spring.Damping is missing".
///
/// Only include this in source files, because json.hpp takes long to compile.
class JsonReader
{
public:
    JsonReader(const nlohmann::json& pData, const std::string& pPath)
    : mData(&pData)
    , mPath(pPath)
    {}

    static nlohmann::json parse(const std::string& pText)
    {
        try
        {
            return nlohmann::json::parse(pText);
        }
        catch (const nlohmann::json::exception& exception)
        {
            throw SerializeException(std::string("not a valid JSON text: ") + exception.what());
        }
    }

    bool has(const std::string& pKey) const { return mData->is_object() && mData->count(pKey) > 0; }

    bool isList(const std::string& pKey) const { return has(pKey) && (*mData)[pKey].is_array(); }

    /// A single value, or a list of values.
    template<typename Type>
    std::vector<Type> oneOrMore(const std::string& pKey) const { return isList(pKey) ? list<Type>(pKey) : std::vector<Type>{ get<Type>(pKey) }; }

    /// The names of all values in an object.
    std::vector<std::string> keys() const
    {
        if (!mData->is_object()) fail("is not an object");
        std::vector<std::string> result;
        for (const auto& element : mData->items()) result.push_back(element.key());
        return result;
    }

    /// For files that are written by hand: fails if there are other values, for example because of a typing error.
    void checkKeys(const std::vector<std::string>& pKeys) const
    {
        for (const std::string& key : keys())
        {
            if (std::find(pKeys.begin(), pKeys.end(), key) == pKeys.end()) throw SerializeException((mPath.empty() ? "" : mPath + ".") + key + " is unknown");
        }
    }

    JsonReader child(const std::string& pKey) const
    {
        const std::string path = mPath.empty() ? pKey : mPath + "." + pKey;
        if (!has(pKey)) throw SerializeException(path + " is missing");
        return JsonReader((*mData)[pKey], path);
    }

    template<typename Type>
    Type get(const std::string& pKey) const { return child(pKey).value<Type>(); }

    template<typename Type>
    Type get(const std::string& pKey, const Type& pDefault) const { return has(pKey) ? get<Type>(pKey) : pDefault; }

    template<typename Type>
    std::vector<Type> list(const std::string& pKey) const
    {
        std::vector<Type> result;
        for (const JsonReader& element : child(pKey).elements()) result.push_back(element.value<Type>());
        return result;
    }

    /// The elements of a list of objects.
    std::vector<JsonReader> children(const std::string& pKey) const { return child(pKey).elements(); }

    /// A list with a certain number of values.
    template<int Size>
    std::array<float, Size> floats(const std::string& pKey) const
    {
        const std::vector<float> values = list<float>(pKey);
        if (values.size() != Size) child(pKey).fail("must have " + std::to_string(Size) + " values");

        std::array<float, Size> result;
        for (int i = 0; i < Size; ++i) result[i] = values[i];
        return result;
    }

    template<int Size>
    Vectorf<Size> vector(const std::string& pKey) const
    {
        const std::array<float, Size> values = floats<Size>(pKey);
        Vectorf<Size> result;
        for (int i = 0; i < Size; ++i) result[i] = values[i];
        return result;
    }

    /// The format puts each object of a list into another one: [ { "Neuron": { ... } }, ... ]
    std::vector<JsonReader> objects(const std::string& pListKey, const std::string& pObjectKey) const
    {
        std::vector<JsonReader> result;
        for (const JsonReader& element : child(pListKey).elements()) result.push_back(element.child(pObjectKey));
        return result;
    }

    std::string text() const { return mData->dump(); } ///< this part of the JSON text

    [[noreturn]] void fail(const std::string& pProblem) const { throw SerializeException(mPath + " " + pProblem); }

protected:
    std::vector<JsonReader> elements() const
    {
        if (!mData->is_array()) fail("is not a list");

        std::vector<JsonReader> result;
        for (size_t i = 0; i < mData->size(); ++i) result.push_back(JsonReader((*mData)[i], mPath + "[" + std::to_string(i) + "]"));
        return result;
    }

    template<typename Type>
    Type value() const
    {
        try
        {
            return mData->get<Type>();
        }
        catch (const nlohmann::json::exception&)
        {
            fail("has the wrong type");
        }
    }

    const nlohmann::json* mData;
    std::string mPath;
};

} // namespace pl

} // namespace dab
