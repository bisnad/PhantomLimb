/** \file dab_pl_sim_motor_neuron.h
*/

#pragma once

#include <ostream>
#include <string>

namespace dab
{

namespace pl
{

class BodySegment;
class DirSpring;
class Neuron;

/// Base class for motors. A motor changes a spring of a body segment depending on the activity of a neuron.
///
/// Motors register themselves with the BodySimulation and with their segment. They are deleted together
/// with their neuron, spring or segment. A motor without a neuron or spring has no effect.
class MotorNeuron
{
public:
    friend class BodySegment;
    friend class MotorSetting;
    friend class SimulationSettingsManager;

    /// Neuron and segment must exist already.
    MotorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    virtual ~MotorNeuron();

    MotorNeuron(const MotorNeuron& pMotor) = delete;
    MotorNeuron& operator=(const MotorNeuron& pMotor) = delete;

    const std::string& name() const { return mName; }
    const Neuron* neuron() const { return mNeuron; }
    const BodySegment* segment() const { return mBodySegment; }
    const DirSpring* spring() const { return mSpring; }

    /// The range of neural activity that corresponds to the range of the motor. Default: 0 to 1.
    float minActivity() const { return mMinNeuralActivity; }
    float maxActivity() const { return mMaxNeuralActivity; }
    void setMinNeuralActivity(float pMinNeuralActivity) { mMinNeuralActivity = pMinNeuralActivity; }
    void setMaxNeuralActivity(float pMaxNeuralActivity) { mMaxNeuralActivity = pMaxNeuralActivity; }

    /// How far the spring moves towards its new value in each step. 0: not at all, 1: all the way.
    /// So values between 0 and 1 make the motor slower, not weaker.
    float effectScale() const { return mEffectScale; }
    void setEffectScale(float pEffectScale) { mEffectScale = pEffectScale; }

    /// Neural activity relative to the range. Can be smaller than 0 or larger than 1.
    float activity() const;

    virtual void update() = 0;

    virtual operator std::string() const;

    friend std::ostream& operator<<(std::ostream& pOstream, const MotorNeuron& pMotor)
    {
        return pOstream << std::string(pMotor);
    }

protected:
    float limitedActivity() const; ///< between 0 and 1

    std::string mName;
    Neuron* mNeuron;
    BodySegment* mBodySegment;
    DirSpring* mSpring;
    float mMinNeuralActivity;
    float mMaxNeuralActivity;
    float mEffectScale;
};

} // namespace pl

} // namespace dab
