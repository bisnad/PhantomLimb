/** \file dab_pl_serialize_exception.h
*/

#pragma once

#include <stdexcept>
#include <string>

namespace dab
{

namespace pl
{

/// Thrown if a file can't be read or written, or if its content is not valid.
class SerializeException : public std::runtime_error
{
public:
    explicit SerializeException(const std::string& pMessage)
    : std::runtime_error(pMessage)
    {}
};

} // namespace pl

} // namespace dab
