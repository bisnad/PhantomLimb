/** \file dab_pl_sim_sensor_neuron.h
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

/// Base class for sensors. A sensor changes the activity of a neuron depending on how much a spring
/// differs from its rest state.
///
/// Sensors register themselves with the BodySimulation and with their segment. They are deleted together
/// with their neuron, spring or segment. A sensor without a neuron or spring has no effect.
class SensorNeuron
{
public:
    friend class BodySegment;
    friend class SensorSetting;
    friend class SimulationSettingsManager;

    /// Neuron and segment must exist already.
    SensorNeuron(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);

    /// For a spring that is not part of a body segment. The sensor must be deleted before the spring.
    SensorNeuron(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring);

    virtual ~SensorNeuron();

    SensorNeuron(const SensorNeuron& pSensor) = delete;
    SensorNeuron& operator=(const SensorNeuron& pSensor) = delete;

    const std::string& name() const { return mName; }
    const Neuron* neuron() const { return mNeuron; }
    const BodySegment* segment() const { return mBodySegment; } ///< can be nullptr
    const DirSpring* spring() const { return mSpring; }

    /// Activity of the neuron.
    float activity() const;

    /// How far the activity moves towards its new value in each step. 0: not at all, 1: all the way.
    float effectScale() const { return mEffectScale; }
    void setEffectScale(float pEffectScale) { mEffectScale = pEffectScale; }

    virtual void update() = 0;

    virtual operator std::string() const;

    friend std::ostream& operator<<(std::ostream& pOstream, const SensorNeuron& pSensor)
    {
        return pOstream << std::string(pSensor);
    }

protected:
    /// Passes a value between 0 and 1 to the neuron. This replaces the signals that arrived at the neuron
    /// in this step, and updates the neuron a second time.
    void setNeuralActivity(float pSensorValue);

    std::string mName;
    Neuron* mNeuron;
    BodySegment* mBodySegment;
    DirSpring* mSpring;
    float mEffectScale;
};

} // namespace pl

} // namespace dab
