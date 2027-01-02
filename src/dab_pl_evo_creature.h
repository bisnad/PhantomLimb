/** \file dab_pl_evo_creature.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class BodySegment;
class DirSpring;
class MassPoint;
class MotorNeuron;
class NeuralConnection;
class Neuron;
class SensorNeuron;

/// The creature that evolves: a body segment and all segments that are connected to it.
///
/// It remembers the shape that the body had when this object was created, so that all genotypes start in the
/// same way. It doesn't own the body. If the body is deleted or gets a different number of springs, exists()
/// returns false, and the other functions throw an EvolutionException.
class Creature
{
public:
    /// pSegmentName: any segment of the creature. Throws an EvolutionException if there are no springs.
    explicit Creature(const std::string& pSegmentName);

    bool exists() const;

    /// Names of new neurons start with this: the beginning of all segment names up to the first "_", such as
    /// "creature0_". If they differ, it is the name of the root segment and "_".
    const std::string& namePrefix() const { return mNamePrefix; }

    std::vector<BodySegment*> segments() const; ///< starting with the root
    std::vector<DirSpring*> springs() const;
    std::vector<MassPoint*> massPoints() const; ///< each of them once

    std::vector<SensorNeuron*> sensors() const;
    std::vector<MotorNeuron*> motors() const;

    /// Neurons that are directly or indirectly connected to sensors and motors. Those of skeletons are not
    /// included, because they are not part of the creature.
    std::vector<Neuron*> neurons() const;
    std::vector<NeuralConnection*> connections() const; ///< of these neurons, also those to skeletons
    void removeNetwork() const; ///< deletes sensors, motors and neurons

    /// Whether the body lies in a plane that is parallel to the XY plane.
    bool isFlat() const { return mFlat; }

    /// Original rest length of a spring. Never zero.
    float restLength(const DirSpring* pSpring) const;

    /// Original rest angles of an angled spring: angle 1, angle 2 and twist. Zero for other springs.
    Vectorf<3> restAngles(const DirSpring* pSpring) const;

    /// Back to the original shape and position, and turned around its center. Neurons are not affected.
    /// The axis doesn't need to be normalised. If it is zero, the Z axis is used.
    void reset(float pAngle = 0.0f, const Vectorf<3>& pAxis = Vectorf<3>::UnitZ()) const;

    // state of the body, for measuring the fitness

    Vectorf<3> center() const; ///< average position of the mass points
    Vectorf<3> direction() const; ///< from the first to the last point of the root segment, with a length of 1
    float speed() const; ///< average speed of the mass points

    /// Length of a spring relative to its rest length or, if it is larger, its original length. The largest value of all springs. Infinite if the
    /// simulation has become unstable.
    float stretch() const;

protected:
    struct SpringShape
    {
        float mLength;
        float mRestLength;
        Vectorf<3> mRestDir;

        // only for angled springs
        Vectorf<3> mRestAngles;
        Vectorf<3> mNormal;
    };

    struct SegmentShape
    {
        std::string mName;
        std::vector<SpringShape> mSprings;
        std::vector<Vectorf<3>> mPositions;
    };

    const SpringShape& springShape(const DirSpring* pSpring) const;

    BodySegment* findSegment(const SegmentShape& pShape) const; ///< nullptr if it has changed

    std::vector<SegmentShape> mShapes;
    std::string mNamePrefix;
    Vectorf<3> mCenter;
    bool mFlat;
};

} // namespace pl

} // namespace dab
