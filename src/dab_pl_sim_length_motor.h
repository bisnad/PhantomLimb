/** \file dab_pl_sim_length_motor.h
*/

#pragma once

#include "dab_pl_sim_motor_neuron.h"

namespace dab
{

namespace pl
{

/// Changes the rest length of a spring. Has no effect if minimum and maximum are equal.
class LengthMotor : public MotorNeuron
{
public:
    friend class LengthMotorSetting;
    friend class SimulationSettingsManager;

    LengthMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);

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
