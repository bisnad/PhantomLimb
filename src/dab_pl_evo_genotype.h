/** \file dab_pl_evo_genotype.h
*/

#pragma once

#include "dab_pl_evo_chromosome.h"

#include <array>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Creature;

/// Size of a neural network that evolution creates from scratch.
/// Values that are negative depend on the number of springs, as in the original software.
struct NetworkSize
{
    int mNeurons = -1; ///< default: 2 per spring
    int mConnections = -1; ///< default: 4 per spring
    int mSensors = -1; ///< default: 1 per spring
    int mMotors = -1; ///< default: 1 per spring
};

/// The genetic description of the neural network, sensors and motors of a creature.
///
/// There are two kinds. The first one describes a network that the creature has already, and evolution changes
/// its values. Its genes have the names of the neurons, connections, sensors and motors. The second one
/// describes a new network, and evolution also decides what is connected.
///
/// The lengths of length sensors and motors are relative to the rest length of their spring, and the angles of angle
/// motors are relative to its rest angles.
class Genotype
{
public:
    enum class Kind { ExistingNetwork, NewNetwork };

    Genotype() = default;

    /// With the values that the network has at the moment.
    static Genotype existingNetwork(const Creature& pCreature);

    /// With random values. pInputNeurons: names of other neurons that the new ones can be connected to, such
    /// as those of a skeleton.
    static Genotype newNetwork(const Creature& pCreature, RandomGenerator& pRandom, const NetworkSize& pSize = NetworkSize(), const std::vector<std::string>& pInputNeurons = {});

    Kind kind() const { return mKind; }
    void setKind(Kind pKind) { mKind = pKind; }
    const std::vector<std::string>& inputNeurons() const { return mInputNeurons; }
    void setInputNeurons(const std::vector<std::string>& pInputNeurons) { mInputNeurons = pInputNeurons; }

    Chromosome& neurons() { return mChromosomes[0]; }
    const Chromosome& neurons() const { return mChromosomes[0]; }
    Chromosome& connections() { return mChromosomes[1]; }
    const Chromosome& connections() const { return mChromosomes[1]; }
    Chromosome& sensors() { return mChromosomes[2]; }
    const Chromosome& sensors() const { return mChromosomes[2]; }
    Chromosome& motors() { return mChromosomes[3]; }
    const Chromosome& motors() const { return mChromosomes[3]; }

    std::array<Chromosome, 4>& chromosomes() { return mChromosomes; }
    const std::array<Chromosome, 4>& chromosomes() const { return mChromosomes; }

    void setMutationProbability(float pMutationProbability); ///< of all values

    /// All values except those of the motors of an existing network. Otherwise, most of the creatures at the
    /// beginning would be folded up.
    void randomize(RandomGenerator& pRandom);
    void mutate(RandomGenerator& pRandom);

    /// Combines each chromosome with the one of another genotype with this probability.
    void recombine(const Genotype& pGenotype, float pProbability, RandomGenerator& pRandom);

protected:
    Kind mKind = Kind::ExistingNetwork;
    std::array<Chromosome, 4> mChromosomes;
    std::vector<std::string> mInputNeurons;
};

} // namespace pl

} // namespace dab
