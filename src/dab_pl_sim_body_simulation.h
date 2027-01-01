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
#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_motor_neuron.h"
#include "dab_pl_sim_name_list.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_sensor_neuron.h"
#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_skeleton_attachment.h"

#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace dab
{

namespace pl
{

class ContactListener;
class Neuron;
class Solver;

/// Runs the whole simulation of the creatures: their springs, neurons, sensors and motors.
///
/// It also gives access to all body segments, motors and sensors. They register themselves here, and
/// the simulation does not own them.
///
/// Functions with a name return nullptr if there is no match. Functions with a name pattern use regular
/// expressions, and return an empty list if the pattern is invalid.
class BodySimulation : public Singleton<BodySimulation>
{
public:
    friend class BodySegment;
    friend class MotorNeuron;
    friend class Neuron;
    friend class PointAttraction;
    friend class SensorNeuron;
    friend class SkeletonAttachment;

    BodySimulation();
    ~BodySimulation();

    BodySimulation(const BodySimulation& pSimulation) = delete;
    BodySimulation& operator=(const BodySimulation& pSimulation) = delete;

    /// Calculates one frame: first several steps of the spring simulation, then one step of the neural
    /// simulation, and finally the sensors and the motors.
    void update();

    /// Duration and number of the spring simulation steps in each frame. Default: 50 steps of 0.05.
    float springStepSize() const { return mSpringSimStepSize; }
    int springStepCount() const { return mSpringSimStepCount; }
    void setSpringSimStepSize(float pSpringSimStepSize) { mSpringSimStepSize = pSpringSimStepSize; }
    void setSpringSimStepCount(int pSpringSimStepCount) { mSpringSimStepCount = pSpringSimStepCount; }

    /// The solver of the spring simulation. Default: LeapFrogSolver::get(), as in the original software.
    /// Its time step is set by update(). A new solver must exist as long as it is used here.
    const Solver& solver() const { return *mSolver; }
    void setSolver(Solver& pSolver) { mSolver = &pSolver; }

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

    const std::vector<PointAttraction*>& pointAttractions() const { return mPointAttractions.all(); }
    PointAttraction* pointAttraction(const std::string& pName) const { return mPointAttractions.find(pName); }
    std::vector<PointAttraction*> pointAttractions(const std::string& pNamePattern) const { return mPointAttractions.findAll(pNamePattern); }

    // Boundaries belong to the simulation. They only affect segments they are assigned to.

    const std::vector<Boundary*>& boundaries() const { return mBoundaries.all(); }
    Boundary* boundary(const std::string& pName) const { return mBoundaries.find(pName); }
    std::vector<Boundary*> boundaries(const std::string& pNamePattern) const { return mBoundaries.findAll(pNamePattern); }

    /// Adds a copy, and returns it. If there is a boundary with the same name, it is changed instead, and
    /// keeps its assignments.
    Boundary* addBoundary(const Boundary& pBoundary);
    void removeBoundary(const std::string& pName);

    /// Without a segment name, the boundary is assigned to all segments that exist at the moment.
    /// Nothing happens if the segment or boundary doesn't exist.
    void addBoundaryAssignment(const std::string& pBoundaryName);
    void addBoundaryAssignment(const std::string& pSegmentName, const std::string& pBoundaryName);
    void removeBoundaryAssignment(const std::string& pBoundaryName); ///< from all segments
    void removeBoundaryAssignment(const std::string& pSegmentName, const std::string& pBoundaryName);
    void removeBoundaryAssignments(); ///< all boundaries from all segments

    /// Boundaries that are assigned to a segment, in the order in which they were assigned.
    std::vector<Boundary*> segmentBoundaries(const std::string& pSegmentName) const;

    /// Is told when creatures touch a boundary. nullptr: nobody
    ContactListener* contactListener() const { return mContactListener; }
    void setContactListener(ContactListener* pContactListener) { mContactListener = pContactListener; }

    // Skeletons belong to the simulation. They are numbered from 0.

    const std::vector<std::unique_ptr<Skeleton>>& skeletons() const { return mSkeletons; }
    Skeleton* skeleton(unsigned int pSkeletonIndex) const;
    void addSkeletons(int pSkeletonCount, const std::shared_ptr<const SkeletonFormat>& pFormat = SkeletonFormat::standard());

    /// Moves the skeleton with the id in the data. Nothing happens if it doesn't exist.
    void updateSkeleton(const SkeletonTrackData& pTrackData);

    const std::vector<SkeletonAttachment*>& skeletonAttachments() const { return mSkeletonAttachments.all(); }
    SkeletonAttachment* skeletonAttachment(const std::string& pName) const { return mSkeletonAttachments.find(pName); }
    std::vector<SkeletonAttachment*> skeletonAttachments(const std::string& pNamePattern) const { return mSkeletonAttachments.findAll(pNamePattern); }

    /// Neurons that belong to a motor or sensor. See NeuralSimulation::removeIsolatedNeurons().
    std::vector<const Neuron*> usedNeurons() const;

    // these functions are called by update()

    void updateSprings(); ///< one step
    void updateSensors();
    void updateMotors();

    // these functions delete the objects

    void removeBodySegments(); ///< also deletes their motors and sensors
    void removeMotorNeurons();
    void removePointAttractions();
    void removeBoundaries();
    void removeSkeletonAttachments();
    void removeSkeletons(); ///< also deletes their neurons and sensors, but not the attachments
    void removeSensorNeurons(); ///< except those with a name that starts with "Skeleton"

protected:
    void addBodySegment(BodySegment* pSegment) { mBodySegments.add(pSegment); }
    void removeBodySegment(BodySegment* pSegment); ///< also deletes its attractions, attachments and assignments
    void addMotorNeuron(MotorNeuron* pMotor) { mMotorNeurons.add(pMotor); }
    void removeMotorNeuron(MotorNeuron* pMotor) { mMotorNeurons.remove(pMotor); }
    void addSensorNeuron(SensorNeuron* pSensor) { mSensorNeurons.add(pSensor); }
    void removeSensorNeuron(SensorNeuron* pSensor) { mSensorNeurons.remove(pSensor); }

    void addPointAttraction(PointAttraction* pAttraction) { mPointAttractions.add(pAttraction); }
    void removePointAttraction(PointAttraction* pAttraction) { mPointAttractions.remove(pAttraction); }

    void addSkeletonAttachment(SkeletonAttachment* pAttachment) { mSkeletonAttachments.add(pAttachment); }
    void removeSkeletonAttachment(SkeletonAttachment* pAttachment) { mSkeletonAttachments.remove(pAttachment); }

    using BoundaryAssignment = std::pair<BodySegment*, Boundary*>;

    template<typename Condition> void removeAssignments(Condition pCondition);

    void addBoundaryAssignment(BodySegment* pSegment, Boundary* pBoundary);

    // these functions are called in each step of the spring simulation

    void updateSkeletonAttachments(); ///< moves mass points
    void updateCollisions(); ///< moves mass points. Only for boundaries without friction, and for fixed points.
    void findSurfacePoints();
    bool collideWithSurfaces(MassPoint& pPoint, const Vectorf<3>& pOldPosition, float pTimeStep);
    void reportSurfaceContacts() const;
    void addOuterForces(); ///< and those along the springs
    void addJointForces(); ///< and those of attractions and boundaries
    void updateWrapping(); ///< moves creatures
    void updateRepulsion(); ///< adds forces

    /// Deletes the motors and sensors of a neuron that is being deleted.
    void removeNeuron(const Neuron* pNeuron);

    float mSpringSimStepSize;
    int mSpringSimStepCount;
    Solver* mSolver;

    NameList<BodySegment> mBodySegments;
    NameList<MotorNeuron> mMotorNeurons;
    NameList<SensorNeuron> mSensorNeurons;
    NameList<PointAttraction> mPointAttractions;
    NameList<SkeletonAttachment> mSkeletonAttachments;
    std::vector<std::unique_ptr<Skeleton>> mSkeletons;
    NameList<Boundary> mBoundaries;
    std::vector<BoundaryAssignment> mBoundaryAssignments;
    ContactListener* mContactListener;

    /// A mass point that can touch a boundary with friction.
    struct SurfacePoint
    {
        const MassPoint* mPoint;
        const BodySegment* mSegment;
        unsigned int mIndex; ///< within the segment
        const Boundary* mBoundary;
        bool mTouching; ///< the contour, in the current step
        Vectorf<3> mPosition; ///< where it touched
    };
    std::vector<SurfacePoint> mSurfacePoints; ///< ordered by mass point. Only used within updateSprings()
    std::unordered_set<const MassPoint*> mRepelledPoints; ///< only used within updateRepulsion()
};

} // namespace pl

} // namespace dab
