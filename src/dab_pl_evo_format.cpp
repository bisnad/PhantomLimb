/** \file dab_pl_evo_format.cpp
*/

#include "dab_pl_evo_format.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_json_reader.h"
#include "dab_pl_json_writer.h"

#include <cmath>
#include <map>

using namespace dab::pl;
using nlohmann::json;

namespace
{

const std::array<std::string, 4> sChromosomeNames = { { "Neurons", "Connections", "Sensors", "Motors" } };

json
writeGenes(const Chromosome& pChromosome)
{
    // most of the genes have the same ranges, so these are collected in a separate list
    json types = json::array();
    json genes = json::array();
    std::map<std::string, size_t> typeIndices;

    for (size_t gI = 0; gI < pChromosome.geneCount(); ++gI)
    {
        json ranges = json::array();
        for (const GeneRange& range : pChromosome.gene(gI).mRanges)
        {
            ranges.push_back({ { "Name", range.mName }, { "Min", range.mMin }, { "Max", range.mMax }, { "MutationProbability", range.mMutationProbability },
                { "MutationRange", range.mMutationRange }, { "Integer", range.mInteger } });
        }

        const auto type = typeIndices.insert({ ranges.dump(), types.size() });
        if (type.second) types.push_back({ { "Values", ranges } });
        genes.push_back({ { "Name", pChromosome.gene(gI).mName }, { "Type", type.first->second } });
    }

    return { { "Types", types }, { "Genes", genes } };
}

void
check(const JsonReader& pReader, const std::string& pKey, bool pCondition)
{
    if (!pCondition) pReader.child(pKey).fail("is not valid");
}

Chromosome
readGenes(const JsonReader& pReader)
{
    std::vector<std::vector<GeneRange>> types;
    for (const JsonReader& type : pReader.children("Types"))
    {
        types.push_back({});
        for (const JsonReader& range : type.children("Values"))
        {
            const float min = range.get<float>("Min");
            const float max = range.get<float>("Max");
            check(range, "Max", min <= max);
            types.back().push_back({ range.get<std::string>("Name"), min, max, range.get<float>("MutationProbability"), range.get<float>("MutationRange"), range.get<bool>("Integer") });
        }
    }

    Chromosome chromosome;
    for (const JsonReader& gene : pReader.children("Genes"))
    {
        const int type = gene.get<int>("Type");
        check(gene, "Type", type >= 0 && type < static_cast<int>(types.size()));

        std::vector<float> values;
        for (const GeneRange& range : types[type]) values.push_back(range.mMin);
        chromosome.add({ gene.get<std::string>("Name"), types[type] }, values);
    }

    return chromosome;
}

json
writeSettings(const EvolutionSettings& pSettings)
{
    return {
        { "PopulationSize", pSettings.mPopulationSize },
        { "TournamentSize", pSettings.mTournamentSize },
        { "EliteCount", pSettings.mEliteCount },
        { "RecombinationProbability", pSettings.mRecombinationProbability },
        { "OffsetSteps", pSettings.mOffsetSteps },
        { "DurationSteps", pSettings.mDurationSteps },
        { "DirectionCount", pSettings.mDirectionCount },
        { "DirectionAxis", { pSettings.mDirectionAxis.x(), pSettings.mDirectionAxis.y(), pSettings.mDirectionAxis.z() } },
        { "RandomDirection", pSettings.mRandomDirection },
        { "MaxStretch", pSettings.mMaxStretch } };
}

EvolutionSettings
readSettings(const JsonReader& pReader)
{
    EvolutionSettings settings;
    settings.mPopulationSize = pReader.get<int>("PopulationSize");
    settings.mTournamentSize = pReader.get<int>("TournamentSize");
    settings.mEliteCount = pReader.get<int>("EliteCount");
    settings.mRecombinationProbability = pReader.get<float>("RecombinationProbability");
    settings.mOffsetSteps = pReader.get<int>("OffsetSteps");
    settings.mDurationSteps = pReader.get<int>("DurationSteps");
    settings.mDirectionCount = pReader.get<int>("DirectionCount", settings.mDirectionCount); // not in older files
    if (pReader.has("DirectionAxis")) settings.mDirectionAxis = pReader.vector<3>("DirectionAxis");
    settings.mRandomDirection = pReader.get<bool>("RandomDirection");
    settings.mMaxStretch = pReader.get<float>("MaxStretch");

    return settings;
}

} // namespace

std::string
EvolutionFormat::write(const EvolutionData& pData)
{
    if (pData.mGenotypes.empty()) throw SerializeException("there are no genotypes to save");

    const Genotype& first = pData.mGenotypes.front();
    json genes;
    for (size_t cI = 0; cI < sChromosomeNames.size(); ++cI) genes[sChromosomeNames[cI]] = writeGenes(first.chromosomes()[cI]);

    json genotypes = json::array();
    for (const Genotype& genotype : pData.mGenotypes)
    {
        json data;
        for (size_t cI = 0; cI < sChromosomeNames.size(); ++cI) data[sChromosomeNames[cI]] = genotype.chromosomes()[cI].values();
        genotypes.push_back(data);
    }

    return JsonWriter::toText({
        { "Generation", pData.mGeneration },
        { "EvolutionSettings", writeSettings(pData.mSettings) },
        { "NewNetwork", first.kind() == Genotype::Kind::NewNetwork },
        { "InputNeurons", first.inputNeurons() },
        { "GeneDescriptions", genes },
        { "Genotypes", genotypes } });
}

EvolutionData
EvolutionFormat::read(const std::string& pText)
{
    const json data = JsonReader::parse(pText);
    const JsonReader reader(data, "");

    if (reader.has("Genotypes") && !reader.has("GeneDescriptions"))
    {
        throw SerializeException("genotypes of the original software can't be read. Load the best creature of a generation instead, and let it evolve further.");
    }

    EvolutionData result;
    result.mGeneration = reader.get<int>("Generation");
    result.mSettings = readSettings(reader.child("EvolutionSettings"));

    Genotype genotype;
    genotype.setKind(reader.get<bool>("NewNetwork") ? Genotype::Kind::NewNetwork : Genotype::Kind::ExistingNetwork);
    genotype.setInputNeurons(reader.list<std::string>("InputNeurons"));
    for (size_t cI = 0; cI < sChromosomeNames.size(); ++cI) genotype.chromosomes()[cI] = readGenes(reader.child("GeneDescriptions").child(sChromosomeNames[cI]));

    for (const JsonReader& element : reader.children("Genotypes"))
    {
        for (size_t cI = 0; cI < sChromosomeNames.size(); ++cI)
        {
            const std::vector<float> values = element.list<float>(sChromosomeNames[cI]);
            check(element, sChromosomeNames[cI], values.size() == genotype.chromosomes()[cI].values().size());
            genotype.chromosomes()[cI].setValues(values);
        }
        result.mGenotypes.push_back(genotype);
    }

    if (result.mGenotypes.empty()) throw SerializeException("there are no genotypes");

    return result;
}
