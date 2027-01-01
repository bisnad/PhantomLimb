/** \file dab_pl_evo_exception.h
*/

#pragma once

#include <stdexcept>
#include <string>

namespace dab
{

namespace pl
{

/// Thrown if an evolution can't start, for example because there is no such creature.
class EvolutionException : public std::runtime_error
{
public:
    explicit EvolutionException(const std::string& pMessage)
    : std::runtime_error(pMessage)
    {}
};

} // namespace pl

} // namespace dab
