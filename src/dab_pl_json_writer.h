/** \file dab_pl_json_writer.h
*/

#pragma once

#include "dab_pl_serialize_exception.h"

#include "json.hpp"

#include <cmath>
#include <string>

namespace dab
{

namespace pl
{

/// Turns JSON data into a text. Only include this in source files.
class JsonWriter
{
public:
    static std::string toText(const nlohmann::json& pData)
    {
        check(pData, "");

        try
        {
            return pData.dump(1);
        }
        catch (const nlohmann::json::exception& exception)
        {
            throw SerializeException(std::string("can't be saved: ") + exception.what());
        }
    }

protected:
    /// JSON has no infinite or invalid numbers. They would become "null", and the file couldn't be read.
    static void check(const nlohmann::json& pData, const std::string& pPath)
    {
        if (pData.is_number_float() && !std::isfinite(pData.get<double>())) throw SerializeException(pPath + " can't be saved because it is not a valid number");
        if (!pData.is_structured()) return;

        for (const auto& element : pData.items()) check(element.value(), pPath.empty() ? element.key() : pPath + "." + element.key());
    }
};

} // namespace pl

} // namespace dab
