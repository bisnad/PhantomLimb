/** \file test_evolution_genes.cpp
*   The parts of the evolution that don't need the simulation.
*/

#include "doctest.h"
#include "dab_pl_evo_chromosome.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_format.h"
#include "dab_pl_evo_gene_range.h"
#include "dab_pl_evo_genotype.h"
#include "dab_pl_evo_population.h"
#include "dab_pl_evo_random.h"
#include "dab_pl_serialize_exception.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

const GeneRange sSize("size", 0.0f, 10.0f, 1.0f, 0.5f);
const GeneRange sCount("count", -1.0f, 5.0f, 1.0f, 2.0f, true);

/// Each gene has the values size and count.
Chromosome
chromosome(int pGeneCount, float pSize, float pCount)
{
    Chromosome result;
    for (int gI = 0; gI < pGeneCount; ++gI) result.add({ "gene" + std::to_string(gI), { sSize, sCount } }, { pSize, pCount });
    return result;
}

Genotype
genotype(int pGeneCount, float pSize = 5.0f)
{
    Genotype result;
    result.neurons() = chromosome(pGeneCount, pSize, 2.0f);
    return result;
}

} // namespace

TEST_SUITE("EvolutionGenes")
{

TEST_CASE("random numbers are repeatable and within their limits")
{
    RandomGenerator random1(5), random2(5), other(6);
    bool different = false;
    std::vector<int> counts(4, 0);
    float min = 10.0f, max = -10.0f, sum = 0.0f;
    int chanceCount = 0;

    for (int i = 0; i < 10000; ++i)
    {
        const float number = random1.number(-2.0f, 3.0f);
        CHECK_MESSAGE(number == random2.number(-2.0f, 3.0f), "the same seed");
        different = different || number != other.number(-2.0f, 3.0f);
        min = std::min(min, number);
        max = std::max(max, number);
        sum += number;

        const int integer = random1.integer(-1, 2);
        REQUIRE(integer >= -1);
        REQUIRE(integer <= 2);
        ++counts[integer + 1];
        random2.integer(-1, 2);

        if (random1.chance(0.2f)) ++chanceCount;
        random2.chance(0.2f);
    }

    CHECK(different);
    CHECK(min >= -2.0f);
    CHECK(min < -1.99f);
    CHECK(max <= 3.0f);
    CHECK(max > 2.99f);
    CHECK(sum / 10000.0f == doctest::Approx(0.5f).epsilon(0.1));
    for (int count : counts) CHECK(count == doctest::Approx(2500).epsilon(0.1));
    CHECK(chanceCount == doctest::Approx(2000).epsilon(0.1));

    CHECK_FALSE(random1.chance(0.0f));
    CHECK(random1.chance(1.0f));
    CHECK(random1.integer(3, 3) == 3);
}

TEST_CASE("the random numbers are the same on all platforms")
{
    RandomGenerator random(1);

    // the first numbers of the Mersenne Twister with seed 1 are 1791095845 and 4282876139
    CHECK(random.number(0.0f, 1.0f) == doctest::Approx(0.417022f));
    CHECK(random.integer(0, 999) == 997);
}

TEST_CASE("mutation changes a value in both directions, but not too far")
{
    // in the original software, floats could only get smaller if the range was less than 1
    RandomGenerator random(1);
    int upCount = 0, downCount = 0;
    float largest = 0.0f;

    for (int i = 0; i < 1000; ++i)
    {
        const float change = sSize.mutate(5.0f, random) - 5.0f;
        if (change > 0.0f) ++upCount;
        if (change < 0.0f) ++downCount;
        largest = std::max(largest, std::abs(change));
    }

    CHECK(upCount > 400);
    CHECK(downCount > 400);
    CHECK(largest <= 0.5001f);
    CHECK(largest > 0.45f);
}

TEST_CASE("mutation stays within the limits")
{
    RandomGenerator random(1);

    for (int i = 0; i < 200; ++i)
    {
        CHECK(sSize.mutate(10.0f, random) < 10.0f); // always away from the limit
        CHECK(sSize.mutate(0.0f, random) > 0.0f);
        CHECK(sSize.mutate(9.9f, random) <= 10.0f);
        CHECK(sSize.mutate(0.1f, random) >= 0.0f);
    }
}

TEST_CASE("whole numbers stay whole, and change by at least 1")
{
    RandomGenerator random(1);
    std::vector<int> counts(5, 0);

    for (int i = 0; i < 1000; ++i)
    {
        const float value = sCount.mutate(2.0f, random);
        REQUIRE(value == std::round(value));
        ++counts[static_cast<int>(value)];
    }

    CHECK(counts[2] == 0);
    for (int i : { 0, 1, 3, 4 }) CHECK(counts[i] > 200);
    CHECK(sCount.mutate(5.0f, random) < 5.0f);

    std::vector<int> values(7, 0);
    for (int i = 0; i < 1000; ++i) ++values[static_cast<int>(sCount.random(random)) + 1];
    for (int count : values) CHECK(count > 100);
}

TEST_CASE("the probability decides how often a value changes")
{
    RandomGenerator random(1);
    GeneRange range = sSize;
    range.mMutationProbability = 0.05f;

    int count = 0;
    for (int i = 0; i < 10000; ++i) count += range.mutate(5.0f, random) != 5.0f;
    CHECK(count == doctest::Approx(500).epsilon(0.15));

    const GeneRange fixed("fixed", 3.0f, 3.0f, 1.0f, 1.0f);
    CHECK(fixed.mutate(3.0f, random) == 3.0f);
    CHECK(fixed.random(random) == 3.0f);
}

TEST_CASE("a chromosome gives access to values by name")
{
    Chromosome genes = chromosome(3, 1.0f, 2.0f);
    genes.setValue(1, "size", 4.0f);
    genes.setValue(2, "count", 100.0f); // too large
    genes.setValue(0, "count", 2.6f);

    CHECK(genes.geneCount() == 3);
    CHECK(genes.gene(1).mName == "gene1");
    CHECK(genes.value(1, "size") == 4.0f);
    CHECK(genes.value(1, "count") == 2.0f);
    CHECK(genes.value(2, "count") == 5.0f);
    CHECK(genes.value(0, "count") == 3.0f);
    CHECK_THROWS_AS(genes.value(0, "missing"), EvolutionException);
    CHECK_THROWS_AS(genes.setValue(0, "missing", 1.0f), EvolutionException);
    CHECK_THROWS_AS(genes.setValues({ 1.0f }), EvolutionException);
    CHECK_THROWS_AS(genes.add({ "gene", { sSize } }, { 1.0f, 2.0f }), EvolutionException);
}

TEST_CASE("a range is extended for an existing value outside")
{
    Chromosome genes;
    genes.add({ "gene0", { sSize } }, { 20.0f });
    genes.add({ "gene1", { sSize } }, { -3.0f });

    CHECK(genes.value(0, "size") == 20.0f);
    CHECK(genes.gene(0).mRanges[0].mMax == 20.0f);
    CHECK(genes.gene(0).mRanges[0].mMin == 0.0f);
    CHECK(genes.gene(1).mRanges[0].mMin == -3.0f);
}

TEST_CASE("changing the ranges of a copy doesn't affect the original")
{
    Chromosome original = chromosome(2, 5.0f, 2.0f);
    Chromosome copy = original;
    copy.configure("size", 6.0f, 7.0f, 0.3f, 0.1f);
    copy.setMutationProbability(0.0f);

    CHECK(copy.value(1, "size") == 6.0f); // limited
    CHECK(copy.value(1, "count") == 2.0f);
    CHECK(copy.gene(1).mRanges[0].mMax == 7.0f);
    CHECK(copy.gene(1).mRanges[1].mMax == 5.0f);
    CHECK(original.value(1, "size") == 5.0f);
    CHECK(original.gene(1).mRanges[0].mMax == 10.0f);
    CHECK(original.gene(1).mRanges[0].mMutationProbability == 1.0f);

    copy.configure("count", 0.0f, 9.0f, 1.0f, 1.0f);
    CHECK_MESSAGE(copy.gene(0).mRanges[1].mInteger, "whole numbers stay whole");

    RandomGenerator random(1);
    Chromosome frozen = original;
    frozen.setMutationProbability(0.0f);
    frozen.mutate(random);
    CHECK(frozen.values() == original.values());
}

TEST_CASE("recombination takes over whole genes from one position to the end")
{
    RandomGenerator random(1);
    std::vector<int> positions(6, 0);

    for (int i = 0; i < 1000; ++i)
    {
        Chromosome child = chromosome(5, 1.0f, 1.0f);
        child.recombine(chromosome(5, 2.0f, 2.0f), random);

        int position = 0;
        while (position < 5 && child.value(position, "size") == 1.0f) ++position;
        ++positions[position];

        for (int gI = 0; gI < 5; ++gI)
        {
            CHECK(child.value(gI, "size") == (gI < position ? 1.0f : 2.0f));
            CHECK(child.value(gI, "count") == (gI < position ? 1.0f : 2.0f));
        }
    }

    // there is always something from both parents
    CHECK(positions[0] == 0);
    CHECK(positions[5] == 0);
    for (int i = 1; i < 5; ++i) CHECK(positions[i] > 200);

    Chromosome small = chromosome(1, 1.0f, 1.0f);
    small.recombine(chromosome(1, 2.0f, 2.0f), random);
    CHECK(small.value(0, "size") == 1.0f);

    CHECK_THROWS_AS(small.recombine(chromosome(2, 1.0f, 1.0f), random), EvolutionException);
}

TEST_CASE("each chromosome is recombined with the given probability")
{
    RandomGenerator random(1);
    int count = 0;
    for (int i = 0; i < 1000; ++i)
    {
        Genotype child = genotype(2, 1.0f);
        child.recombine(genotype(2, 2.0f), 0.6f, random);
        count += child.neurons().value(1, "size") == 2.0f;
    }
    CHECK(count == doctest::Approx(600).epsilon(0.1));
}

TEST_CASE("the first population is random, or similar to the original")
{
    RandomGenerator random(1);
    const Genotype original = genotype(20);

    const Population variations(original, 10, Population::Start::Variations, random);
    REQUIRE(variations.size() == 10);
    CHECK(variations.genotype(0).neurons().values() == original.neurons().values());
    for (size_t gI = 1; gI < 10; ++gI) CHECK(variations.genotype(gI).neurons().values() != original.neurons().values());

    const Population randomValues(original, 10, Population::Start::Random, random);
    float min = 10.0f, max = 0.0f;
    for (size_t gI = 0; gI < 10; ++gI)
    {
        min = std::min(min, randomValues.genotype(gI).neurons().value(3, "size"));
        max = std::max(max, randomValues.genotype(gI).neurons().value(3, "size"));
    }
    CHECK(max - min > 5.0f);

    CHECK_MESSAGE(Population(original, 0, Population::Start::Random, random).size() == 1, "never empty");
}

TEST_CASE("the motors of an existing network don't start with random values")
{
    RandomGenerator random(1);
    Genotype existing;
    existing.motors() = chromosome(5, 5.0f, 2.0f);
    existing.sensors() = chromosome(5, 5.0f, 2.0f);
    Genotype created = existing;
    created.setKind(Genotype::Kind::NewNetwork);
    const std::vector<float> values = existing.motors().values();

    existing.randomize(random);
    created.randomize(random);
    CHECK(existing.motors().values() == values);
    CHECK(existing.sensors().values() != values);
    CHECK(created.motors().values() != values);
}

TEST_CASE("the best genotypes survive unchanged, also with a negative fitness")
{
    // in the original software, negative fitness values could never win
    RandomGenerator random(1);
    Population population(genotype(5), 6, Population::Start::Random, random);
    const float fitness[] = { -5.0f, -2.0f, -9.0f, -1.0f, -7.0f, -3.0f };
    for (size_t gI = 0; gI < 6; ++gI) population.setFitness(gI, fitness[gI]);
    const std::vector<float> first = population.genotype(3).neurons().values();
    const std::vector<float> second = population.genotype(1).neurons().values();

    CHECK(population.best() == 3);
    CHECK(population.averageFitness() == doctest::Approx(-4.5f));

    EvolutionSettings settings;
    settings.mEliteCount = 2;
    population.createNextGeneration(settings, random);
    CHECK(population.size() == 6);
    CHECK(population.genotype(0).neurons().values() == first);
    CHECK(population.genotype(1).neurons().values() == second);
    CHECK(population.genotype(2).neurons().values() != first);
    CHECK_MESSAGE(population.fitness(0) == Population::sWorstFitness, "has to be measured again");
}

TEST_CASE("invalid fitness values are the worst")
{
    RandomGenerator random(1);
    Population population(genotype(2), 4, Population::Start::Random, random);
    population.setFitness(0, std::numeric_limits<float>::quiet_NaN());
    population.setFitness(1, std::numeric_limits<float>::infinity());
    population.setFitness(2, -100.0f);
    population.setFitness(3, -200.0f);

    CHECK(population.best() == 2);
    CHECK_MESSAGE(population.averageFitness() == doctest::Approx(-150.0f), "only valid values count");
}

TEST_CASE("larger tournaments prefer better parents")
{
    const auto averageParent = [](int pTournamentSize)
    {
        RandomGenerator random(1);
        std::vector<Genotype> genotypes;
        for (int gI = 0; gI <= 100; ++gI) genotypes.push_back(genotype(1, gI * 0.1f));
        Population population(genotypes);
        for (int gI = 0; gI <= 100; ++gI)
        {
            population.genotype(gI).setMutationProbability(0.0f);
            population.setFitness(gI, static_cast<float>(gI));
        }

        EvolutionSettings settings;
        settings.mTournamentSize = pTournamentSize;
        settings.mEliteCount = 0;
        population.createNextGeneration(settings, random);

        float sum = 0.0f;
        for (size_t gI = 0; gI < population.size(); ++gI) sum += population.genotype(gI).neurons().value(0, "size");
        return sum / population.size();
    };

    CHECK(averageParent(1) == doctest::Approx(5.0f).epsilon(0.15));
    CHECK(averageParent(3) == doctest::Approx(7.5f).epsilon(0.1));
    CHECK(averageParent(20) > 9.2f);
}

TEST_CASE("evolution finds values that are hard to guess")
{
    // ten values must all be close to 7
    RandomGenerator random(1);
    Population population(genotype(10), 30, Population::Start::Random, random);
    for (size_t gI = 0; gI < population.size(); ++gI) population.genotype(gI).setMutationProbability(0.1f);

    const auto evaluate = [&population]
    {
        for (size_t gI = 0; gI < population.size(); ++gI)
        {
            float error = 0.0f;
            for (size_t vI = 0; vI < 10; ++vI) error += std::abs(population.genotype(gI).neurons().value(vI, "size") - 7.0f);
            population.setFitness(gI, -error);
        }
        return population.fitness(population.best());
    };

    float best = evaluate();
    CHECK(best < -10.0f);
    for (int generation = 0; generation < 200; ++generation)
    {
        population.createNextGeneration(EvolutionSettings(), random);
        const float newBest = evaluate();
        CHECK_MESSAGE(newBest >= best, "the best one is never lost");
        best = newBest;
    }
    CHECK(best > -0.5f);
}

TEST_CASE("an evolution can be saved and loaded")
{
    RandomGenerator random(1);
    EvolutionData data;
    data.mGeneration = 12;
    data.mSettings.mPopulationSize = 3;
    data.mSettings.mTournamentSize = 4;
    data.mSettings.mEliteCount = 2;
    data.mSettings.mRecombinationProbability = 0.25f;
    data.mSettings.mOffsetSteps = 5;
    data.mSettings.mDurationSteps = 6;
    data.mSettings.mRandomDirection = true;
    data.mSettings.mDirectionCount = 3;
    data.mSettings.mDirectionAxis = Vectorf<3>(0.0f, 1.0f, 0.0f);
    data.mSettings.mMaxStretch = 2.5f;
    for (int gI = 0; gI < 3; ++gI)
    {
        Genotype genotype;
        genotype.setKind(Genotype::Kind::NewNetwork);
        genotype.setInputNeurons({ "input0", "input1" });
        genotype.neurons() = chromosome(4, 1.0f, 2.0f);
        genotype.neurons().add({ "other", { sCount } }, { 1.0f });
        genotype.motors() = chromosome(2, 1.0f, 2.0f);
        genotype.randomize(random);
        data.mGenotypes.push_back(genotype);
    }

    const EvolutionData loaded = EvolutionFormat::read(EvolutionFormat::write(data));
    CHECK(loaded.mGeneration == 12);
    CHECK(loaded.mSettings.mPopulationSize == 3);
    CHECK(loaded.mSettings.mTournamentSize == 4);
    CHECK(loaded.mSettings.mEliteCount == 2);
    CHECK(loaded.mSettings.mRecombinationProbability == 0.25f);
    CHECK(loaded.mSettings.mOffsetSteps == 5);
    CHECK(loaded.mSettings.mDurationSteps == 6);
    CHECK(loaded.mSettings.mRandomDirection);
    CHECK(loaded.mSettings.mDirectionCount == 3);
    CHECK(loaded.mSettings.mDirectionAxis == Vectorf<3>(0.0f, 1.0f, 0.0f));

    // files of earlier versions
    std::string text = EvolutionFormat::write(data);
    text.replace(text.find("DirectionCount"), 14, "Unknown1");
    text.replace(text.find("DirectionAxis"), 13, "Unknown2");
    CHECK(EvolutionFormat::read(text).mSettings.mDirectionCount == 1);
    CHECK(EvolutionFormat::read(text).mSettings.mDirectionAxis == Vectorf<3>(0.0f, 0.0f, 1.0f));
    CHECK(loaded.mSettings.mMaxStretch == 2.5f);

    REQUIRE(loaded.mGenotypes.size() == 3);
    for (size_t gI = 0; gI < 3; ++gI)
    {
        const Genotype& genotype = loaded.mGenotypes[gI];
        CHECK(genotype.kind() == Genotype::Kind::NewNetwork);
        CHECK(genotype.inputNeurons() == std::vector<std::string>{ "input0", "input1" });
        for (size_t cI = 0; cI < 4; ++cI)
        {
            CHECK(genotype.chromosomes()[cI].hasSameGenes(data.mGenotypes[gI].chromosomes()[cI]));
            CHECK_MESSAGE(genotype.chromosomes()[cI].values() == data.mGenotypes[gI].chromosomes()[cI].values(), "exactly the same");
        }
    }

    const GeneRange& range = loaded.mGenotypes[0].neurons().gene(3).mRanges[1];
    CHECK(range.mMin == sCount.mMin);
    CHECK(range.mMax == sCount.mMax);
    CHECK(range.mMutationProbability == sCount.mMutationProbability);
    CHECK(range.mMutationRange == sCount.mMutationRange);
}

TEST_CASE("files with mistakes are rejected")
{
    EvolutionData data;
    CHECK_THROWS_AS(EvolutionFormat::write(data), SerializeException);

    data.mGenotypes.push_back(genotype(2));
    const std::string text = EvolutionFormat::write(data);
    const auto changed = [&text](const std::string& pOld, const std::string& pNew)
    {
        std::string result = text;
        const size_t position = result.find(pOld);
        REQUIRE(position != std::string::npos);
        return result.replace(position, pOld.size(), pNew);
    };

    CHECK_NOTHROW(EvolutionFormat::read(text));
    CHECK_THROWS_AS(EvolutionFormat::read("{"), SerializeException);
    CHECK_THROWS_AS(EvolutionFormat::read("{}"), SerializeException);
    CHECK_THROWS_AS(EvolutionFormat::read(changed("\"Type\": 0", "\"Type\": 1")), SerializeException);
    CHECK_THROWS_AS(EvolutionFormat::read(changed("\"Type\": 0", "\"Type\": -1")), SerializeException);
    CHECK_THROWS_AS(EvolutionFormat::read(changed("\"Min\": 0.0", "\"Min\": 11.0")), SerializeException);
    CHECK_THROWS_AS(EvolutionFormat::read(changed("\"Motors\": []", "\"Motors\": [1.0]")), SerializeException); // one value too many
    CHECK_THROWS_WITH_AS(EvolutionFormat::read("{ \"Genotypes\": [], \"EvolutionSettings\": {} }"), doctest::Contains("original software"), SerializeException);
}

}
