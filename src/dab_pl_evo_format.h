/** \file dab_pl_evo_format.h
*/

#pragma once

#include "dab_pl_evo_genotype.h"
#include "dab_pl_evo_settings.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// An evolution as it is saved at the beginning of a generation. The fitness functions are not included.
struct EvolutionData
{
    int mGeneration = 0;
    EvolutionSettings mSettings;
    std::vector<Genotype> mGenotypes; ///< all with the same genes
};

/// Converts an evolution to and from JSON. Names and ranges are only written once. The files are therefore much
/// smaller than those of the original software, but the two formats are not compatible.
///
/// Both functions throw a SerializeException if something is wrong.
class EvolutionFormat
{
public:
    static std::string write(const EvolutionData& pData);
    static EvolutionData read(const std::string& pText);
};

} // namespace pl

} // namespace dab
