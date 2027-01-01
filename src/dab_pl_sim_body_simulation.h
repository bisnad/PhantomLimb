/** \file dab_pl_sim_body_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 5/16/12.
 *  Copyright 2012 __MyCompanyName__. All rights reserved.
 *
 */

#pragma once

#include "dab_singleton.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_motor_neuron.h"
#include "dab_pl_sim_name_list.h"
#include "dab_pl_sim_sensor_neuron.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class Neuron;

/// Gives access to all body segments, motors and sensors. They register themselves here, and the
/// simulation does not own them.
///
/// Functions with a name return nullptr if there is no match. Functions with a name pattern use regular
/// expressions, and return an empty list if the pattern is invalid.
class BodySimulation : public Singleton<BodySimulation>
{
public:
    friend class BodySegment;
    friend class MotorNeuron;
    friend class Neuron;
    friend class SensorNeuron;

    const std::vector<BodySegment*>& bodySegments() const { return mBodySegments.all(); }
    BodySegment* bodySegment(unsigned int pSegmentIndex) const;
    BodySegment* bodySegment(const std::string& pName) const { return mBodySegments.find(pName); }
    std::vector<BodySegment*> bodySegments(const std::string& pNamePattern) const { return mBodySegments.findAll(pNamePattern); }
    int bodySegmentIndex(const std::string& pName) const; ///< -1 if there is no match

    const std::vector<MotorNeuron*>& motorNeurons() const { return mMotorNeurons.all(); }
    MotorNeuron* motorNeuron(const std::string& pName) const { return mMotorNeurons.find(pName); }
    std::vector<MotorNeuron*> motorNeurons(const std::string& pNamePattern) const { return mMotorNeurons.findAll(pNamePattern); }

    const std::vector<SensorNeuron*>& sensorNeurons() const { return mSensorNeurons.all(); }
    SensorNeuron* sensorNeuron(const std::string& pName) const { return mSensorNeurons.find(pName); }
    std::vector<SensorNeuron*> sensorNeurons(const std::string& pNamePattern) const { return mSensorNeurons.findAll(pNamePattern); }

    /// Neurons that belong to a motor or sensor. See NeuralSimulation::removeIsolatedNeurons().
    std::vector<const Neuron*> usedNeurons() const;

    // to be called in this order, after the neural simulation has been updated

    void updateSensors();
    void updateMotors();

    // these functions delete the objects

    void removeBodySegments(); ///< also deletes their motors and sensors
    void removeMotorNeurons();
    void removeSensorNeurons(); ///< except those with a name that starts with "Skeleton"

protected:
    void addBodySegment(BodySegment* pSegment) { mBodySegments.add(pSegment); }
    void removeBodySegment(BodySegment* pSegment) { mBodySegments.remove(pSegment); }
    void addMotorNeuron(MotorNeuron* pMotor) { mMotorNeurons.add(pMotor); }
    void removeMotorNeuron(MotorNeuron* pMotor) { mMotorNeurons.remove(pMotor); }
    void addSensorNeuron(SensorNeuron* pSensor) { mSensorNeurons.add(pSensor); }
    void removeSensorNeuron(SensorNeuron* pSensor) { mSensorNeurons.remove(pSensor); }

    /// Deletes the motors and sensors of a neuron that is being deleted.
    void removeNeuron(const Neuron* pNeuron);

    NameList<BodySegment> mBodySegments;
    NameList<MotorNeuron> mMotorNeurons;
    NameList<SensorNeuron> mSensorNeurons;
};

} // namespace pl

} // namespace dab
