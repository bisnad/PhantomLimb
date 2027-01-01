/** \file dab_pl_sim_body_simulation.cpp
 */

#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_contact_listener.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <functional>

using namespace dab;
using namespace dab::pl;

BodySimulation::BodySimulation()
: mSpringSimStepSize(0.05f)
, mSpringSimStepCount(50)
, mSolver(&LeapFrogSolver::get())
, mContactListener(nullptr)
{}

BodySimulation::~BodySimulation()
{
    removeSkeletons();
    removeBoundaries();
}

void
BodySimulation::update()
{
    const std::vector<MassPoint*>& massPoints = SpringSimulation::get().massPoints();
    for (MassPoint* point : massPoints) point->clearTouch();

    for (int sI = 0; sI < mSpringSimStepCount; ++sI)
    {
        updateSprings();
        for (MassPoint* point : massPoints) point->finishTouchStep(mSpringSimStepCount);
    }

    NeuralSimulation::get().update();
    updateSensors();
    updateMotors();
}

void
BodySimulation::updateSprings()
{
    SpringSimulation& simulation = SpringSimulation::get();
    mSolver->setTimeStep(mSpringSimStepSize);

    findSurfacePoints();
    if (simulation.ground().active() || !mSurfacePoints.empty())
    {
        // Friction depends on all forces together. Half of them in each part has the same effect as below.
        const auto addForces = [this, &simulation]
        {
            addOuterForces();
            addJointForces();
        };
        const auto collide = [this](MassPoint& pPoint, const Vectorf<3>& pOldPosition, float pTimeStep) { return collideWithSurfaces(pPoint, pOldPosition, pTimeStep); };
        simulation.solve(*mSolver, addForces, 0.5f, collide);
        updateSkeletonAttachments();
        updateCollisions();
        updateWrapping();
        simulation.solve(*mSolver, addForces, 0.5f, collide);
        reportSurfaceContacts();
        return;
    }

    // The forces are split into two groups, and time moves on for each of them, as in the original
    // software. Creatures would move differently if all forces were calculated together.

    simulation.solve(*mSolver, [this] { addOuterForces(); });

    updateSkeletonAttachments();
    updateCollisions();
    updateWrapping();

    simulation.solve(*mSolver, [this] { addJointForces(); });
}

void
BodySimulation::addOuterForces()
{
    SpringSimulation& simulation = SpringSimulation::get();
    simulation.updateGravity();
    simulation.updateMedium();
    simulation.updateLength();
}

void
BodySimulation::addJointForces()
{
    SpringSimulation& simulation = SpringSimulation::get();
    simulation.updateDir();
    simulation.updateAngle();
    for (PointAttraction* attraction : pointAttractions()) attraction->update();
    updateRepulsion();
}

void
BodySimulation::updateSkeletonAttachments()
{
    bool moved = false;
    for (SkeletonAttachment* attachment : skeletonAttachments()) moved = attachment->update() || moved;

    if (moved) SpringSimulation::get().update();
}

void
BodySimulation::updateCollisions()
{
    SpringSimulation& simulation = SpringSimulation::get();
    bool moved = false;

    // the latest assignment comes first, as in the original software
    for (auto assignment = mBoundaryAssignments.rbegin(); assignment != mBoundaryAssignments.rend(); ++assignment)
    {
        BodySegment& segment = *assignment->first;
        const Boundary& boundary = *assignment->second;
        if (!boundary.collides() || segment.springs().empty()) continue;

        for (unsigned int pI = 0; pI <= segment.springs().size(); ++pI)
        {
            MassPoint* point = segment.massPoint(pI);
            if (boundary.rubs() && point->mass() > 0.0f) continue; // see collideWithSurfaces()
            const Vectorf<3> position = boundary.collisionPoint(point->position());
            if (position == point->position()) continue;
            point->setTouching();

            // as in the original software, touching the front or back is not reported
            if (mContactListener != nullptr && position.head<2>() != point->position().head<2>()) mContactListener->onCollision(segment, pI, boundary, position);
            point->setPosition(position);
            moved = true;
        }
    }

    if (moved) simulation.update();
}

void
BodySimulation::findSurfacePoints()
{
    mSurfacePoints.clear();

    // the latest assignment comes first, as in updateCollisions()
    for (auto assignment = mBoundaryAssignments.rbegin(); assignment != mBoundaryAssignments.rend(); ++assignment)
    {
        const BodySegment& segment = *assignment->first;
        const Boundary& boundary = *assignment->second;
        if (!boundary.rubs() || segment.springs().empty()) continue;

        for (unsigned int pI = 0; pI <= segment.springs().size(); ++pI)
        {
            const MassPoint* point = segment.massPoint(pI);
            if (point->mass() > 0.0f) mSurfacePoints.push_back({ point, &segment, pI, &boundary, false, Vectorf<3>::Zero() });
        }
    }

    std::stable_sort(mSurfacePoints.begin(), mSurfacePoints.end(), [](const SurfacePoint& pPoint1, const SurfacePoint& pPoint2) { return std::less<const MassPoint*>()(pPoint1.mPoint, pPoint2.mPoint); });
}

bool
BodySimulation::collideWithSurfaces(MassPoint& pPoint, const Vectorf<3>& pOldPosition, float pTimeStep)
{
    const auto first = std::lower_bound(mSurfacePoints.begin(), mSurfacePoints.end(), &pPoint, [](const SurfacePoint& pSurfacePoint, const MassPoint* pMassPoint) { return std::less<const MassPoint*>()(pSurfacePoint.mPoint, pMassPoint); });
    bool touching = false;

    for (auto surfacePoint = first; surfacePoint != mSurfacePoints.end() && surfacePoint->mPoint == &pPoint; ++surfacePoint)
    {
        // segments share the points at which they are connected
        const Boundary* boundary = surfacePoint->mBoundary;
        if (std::any_of(first, surfacePoint, [boundary](const SurfacePoint& pOther) { return pOther.mBoundary == boundary; })) continue;

        const Boundary::Contact contact = boundary->collide(pOldPosition, pPoint.position(), pPoint.velocity(), pTimeStep);
        touching = touching || contact.mContour || contact.mDepth;
        if (!contact.mContour) continue;
        surfacePoint->mTouching = true;
        surfacePoint->mPosition = pPoint.position();
    }

    return touching;
}

void
BodySimulation::reportSurfaceContacts() const
{
    if (mContactListener == nullptr) return;

    for (const SurfacePoint& point : mSurfacePoints)
    {
        if (point.mTouching) mContactListener->onCollision(*point.mSegment, point.mIndex, *point.mBoundary, point.mPosition);
    }
}

void
BodySimulation::updateWrapping()
{
    SpringSimulation& simulation = SpringSimulation::get();
    bool moved = false;

    for (const BoundaryAssignment& assignment : mBoundaryAssignments)
    {
        // whole creatures are moved, depending on the position of their root
        BodySegment* root = assignment.first;
        const Boundary& boundary = *assignment.second;
        if (!boundary.wraps() || root->node()->previousNode() != nullptr || root->springs().empty()) continue;

        const Vectorf<3> offset = boundary.wrapOffset(root->massPoint(0)->position());
        if (offset.isZero(0.0f)) continue;

        const std::function<void(BodyNode*)> move = [&](BodyNode* pNode)
        {
            // the first point of attached segments belongs to the previous segment
            BodySegment* segment = pNode->bodySegment();
            for (unsigned int pI = segment == root ? 0 : 1; pI <= segment->springs().size(); ++pI) segment->massPoint(pI)->position() += offset;
            for (BodyNode* node : pNode->nextNodes()) move(node);
        };
        move(root->node());
        moved = true;
    }

    if (moved) simulation.update();
}

void
BodySimulation::updateRepulsion()
{
    const bool planar = SpringSimulation::get().space() == SimulationSpace::Planar;
    mRepelledPoints.clear();

    // Each point is repelled by one boundary only. The latest assignment comes first, as in the original
    // software.
    for (auto assignment = mBoundaryAssignments.rbegin(); assignment != mBoundaryAssignments.rend(); ++assignment)
    {
        BodySegment& segment = *assignment->first;
        const Boundary& boundary = *assignment->second;
        if (!boundary.repels() || segment.springs().empty()) continue;

        for (unsigned int pI = 0; pI <= segment.springs().size(); ++pI)
        {
            MassPoint* point = segment.massPoint(pI);
            Vectorf<3> force = boundary.repulsionForce(point->position());
            if (planar) force.z() = 0.0f;
            if (force.isZero(0.0f)) continue;

            if (!mRepelledPoints.insert(point).second) continue;

            point->addForce(force);
            if (mContactListener != nullptr && !force.head<2>().isZero(0.0f)) mContactListener->onRepulsion(segment, pI, boundary, point->position(), force);
        }
    }
}

Boundary*
BodySimulation::addBoundary(const Boundary& pBoundary)
{
    Boundary* boundary = mBoundaries.find(pBoundary.name());

    if (boundary != nullptr)
    {
        *boundary = pBoundary;
    }
    else
    {
        boundary = new Boundary(pBoundary);
        mBoundaries.add(boundary);
    }

    return boundary;
}

void
BodySimulation::removeBoundary(const std::string& pName)
{
    Boundary* boundary = mBoundaries.find(pName);
    if (boundary == nullptr) return;

    removeBoundaryAssignment(pName);
    mBoundaries.remove(boundary);
    delete boundary;
}

void
BodySimulation::removeBoundaries()
{
    while (!boundaries().empty()) removeBoundary(boundaries().back()->name());
}

template<typename Condition>
void
BodySimulation::removeAssignments(Condition pCondition)
{
    mBoundaryAssignments.erase(std::remove_if(mBoundaryAssignments.begin(), mBoundaryAssignments.end(), pCondition), mBoundaryAssignments.end());
}

void
BodySimulation::addBoundaryAssignment(BodySegment* pSegment, Boundary* pBoundary)
{
    if (pSegment == nullptr || pBoundary == nullptr) return;

    const BoundaryAssignment assignment(pSegment, pBoundary);
    if (std::find(mBoundaryAssignments.begin(), mBoundaryAssignments.end(), assignment) == mBoundaryAssignments.end()) mBoundaryAssignments.push_back(assignment);
}

void
BodySimulation::addBoundaryAssignment(const std::string& pBoundaryName)
{
    for (BodySegment* segment : bodySegments()) addBoundaryAssignment(segment, boundary(pBoundaryName));
}

void
BodySimulation::addBoundaryAssignment(const std::string& pSegmentName, const std::string& pBoundaryName)
{
    addBoundaryAssignment(bodySegment(pSegmentName), boundary(pBoundaryName));
}

void
BodySimulation::removeBoundaryAssignment(const std::string& pBoundaryName)
{
    const Boundary* removed = boundary(pBoundaryName);
    removeAssignments([removed](const BoundaryAssignment& pAssignment) { return pAssignment.second == removed; });
}

void
BodySimulation::removeBoundaryAssignment(const std::string& pSegmentName, const std::string& pBoundaryName)
{
    const BoundaryAssignment removed(bodySegment(pSegmentName), boundary(pBoundaryName));
    removeAssignments([&removed](const BoundaryAssignment& pAssignment) { return pAssignment == removed; });
}

void
BodySimulation::removeBoundaryAssignments()
{
    mBoundaryAssignments.clear();
}

std::vector<Boundary*>
BodySimulation::segmentBoundaries(const std::string& pSegmentName) const
{
    const BodySegment* segment = bodySegment(pSegmentName);
    std::vector<Boundary*> result;

    for (const BoundaryAssignment& assignment : mBoundaryAssignments)
    {
        if (assignment.first == segment) result.push_back(assignment.second);
    }

    return result;
}

void
BodySimulation::removeBodySegment(BodySegment* pSegment)
{
    mBodySegments.remove(pSegment);
    removeAssignments([pSegment](const BoundaryAssignment& pAssignment) { return pAssignment.first == pSegment; });

    const std::vector<PointAttraction*> attractions = pointAttractions();
    for (PointAttraction* attraction : attractions)
    {
        if (attraction->mBodySegment == pSegment) delete attraction;
    }

    const std::vector<SkeletonAttachment*> attachments = skeletonAttachments();
    for (SkeletonAttachment* attachment : attachments)
    {
        if (attachment->mBodySegment == pSegment) delete attachment;
    }
}

void
BodySimulation::removePointAttractions()
{
    while (!pointAttractions().empty()) delete pointAttractions().back();
}

Skeleton*
BodySimulation::skeleton(unsigned int pSkeletonIndex) const
{
    return pSkeletonIndex < mSkeletons.size() ? mSkeletons[pSkeletonIndex].get() : nullptr;
}

void
BodySimulation::addSkeletons(int pSkeletonCount, const std::shared_ptr<const SkeletonFormat>& pFormat)
{
    for (int sI = 0; sI < pSkeletonCount; ++sI) mSkeletons.emplace_back(new Skeleton(static_cast<int>(mSkeletons.size()), pFormat));
}

void
BodySimulation::updateSkeleton(const SkeletonTrackData& pTrackData)
{
    // negative ids become large numbers, which don't exist
    Skeleton* trackedSkeleton = skeleton(static_cast<unsigned int>(pTrackData.mSkeletonId));
    if (trackedSkeleton != nullptr) trackedSkeleton->update(pTrackData);
}

void
BodySimulation::removeSkeletons()
{
    mSkeletons.clear();
}

void
BodySimulation::removeSkeletonAttachments()
{
    while (!skeletonAttachments().empty()) delete skeletonAttachments().back();
}

BodySegment*
BodySimulation::bodySegment(unsigned int pSegmentIndex) const
{
    return pSegmentIndex < bodySegments().size() ? bodySegments()[pSegmentIndex] : nullptr;
}

int
BodySimulation::bodySegmentIndex(const std::string& pName) const
{
    const std::vector<BodySegment*>& segments = bodySegments();

    for (size_t sI = 0; sI < segments.size(); ++sI)
    {
        if (segments[sI]->name() == pName) return static_cast<int>(sI);
    }

    return -1;
}

std::vector<const Neuron*>
BodySimulation::usedNeurons() const
{
    std::vector<const Neuron*> neurons;

    for (const MotorNeuron* motor : motorNeurons())
    {
        if (motor->neuron() != nullptr) neurons.push_back(motor->neuron());
    }
    for (const SensorNeuron* sensor : sensorNeurons())
    {
        if (sensor->neuron() != nullptr) neurons.push_back(sensor->neuron());
    }

    return neurons;
}

void
BodySimulation::updateSensors()
{
    for (SensorNeuron* sensor : sensorNeurons()) sensor->update();
}

void
BodySimulation::updateMotors()
{
    for (MotorNeuron* motor : motorNeurons()) motor->update();
}

void
BodySimulation::removeBodySegments()
{
    while (!bodySegments().empty()) delete bodySegments().front();
}

void
BodySimulation::removeMotorNeurons()
{
    while (!motorNeurons().empty()) delete motorNeurons().back();
}

void
BodySimulation::removeSensorNeurons()
{
    const std::vector<SensorNeuron*> sensors = sensorNeurons();

    for (SensorNeuron* sensor : sensors)
    {
        if (sensor->name().compare(0, 8, "Skeleton") != 0) delete sensor;
    }
}

void
BodySimulation::removeNeuron(const Neuron* pNeuron)
{
    const std::vector<MotorNeuron*> motors = motorNeurons();
    const std::vector<SensorNeuron*> sensors = sensorNeurons();

    for (MotorNeuron* motor : motors)
    {
        if (motor->neuron() == pNeuron) delete motor;
    }
    for (SensorNeuron* sensor : sensors)
    {
        if (sensor->neuron() == pNeuron) delete sensor;
    }
}
