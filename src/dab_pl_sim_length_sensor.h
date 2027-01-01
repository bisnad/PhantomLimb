/** \file dab_pl_sim_length_sensor.h
*/

#pragma once

#include "dab_pl_sim_sensor_neuron.h"

namespace dab
{

namespace pl
{

/// Measures how much shorter than its rest length a spring is. The value is negative if it is longer.
/// Has no effect if minimum and maximum are equal.
class LengthSensor : public SensorNeuron
{
public:
    friend class LengthSensorSetting;
    friend class SimulationSettingsManager;

    LengthSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    LengthSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring);

    float minLength() const { return mMinLength; }
    float maxLength() const { return mMaxLength; }
    void setMinLength(float pMinLength) { mMinLength = pMinLength; }
    void setMaxLength(float pMaxLength) { mMaxLength = pMaxLength; }

    void update() override;

    operator std::string() const override;

protected:
    float mMinLength;
    float mMaxLength;
};

} // namespace pl

} // namespace dab
