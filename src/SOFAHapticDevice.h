#pragma once

// CHANGE 1: Include the high-level Controller header
#include <sofa/core/objectmodel/Context.h>
#include <sofa/component/haptics/ForceFeedback.h> // Essential include
#include <sofa/component/controller/Controller.h> // Was BaseController.h
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/core/behavior/MechanicalState.h>
#include <sofa/type/Vec.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/helper/TriangleOctree.h>

#include <memory>
#include <vector>

// fwd declaration: full include only needed in the .cpp
namespace sofa::component::collision::geometry
{
    template<class DataTypes> class TriangleCollisionModel;
}
namespace sofa::core::collision { class Intersection; }
namespace sofa::component::collision::detection::intersection { class VelocityBiasedDistance; }

namespace sofa::component::controller
{

// CHANGE 2: Inherit from "Controller", not "BaseController"
class SOFAHapticDevice : public sofa::component::controller::Controller
{
public:
    static SOFAHapticDevice* s_instance; // Pointer to the active component

    // Create a public thread-safe way to compute force
    void computeHapticForce(double x, double y, double z,
                            double u, double v, double w,
                            double q, double& fx, double& fy, double& fz);

    // CHANGE 3: Update the macro
    SOFA_CLASS(SOFAHapticDevice, sofa::component::controller::Controller);

    //Data<sofa::type::vector<sofa::type::Vec3d>> d_position;
    // In your .h file
    typedef sofa::defaulttype::Rigid3Types::Coord Coord; // Position + Orientation
    sofa::core::objectmodel::Data<Coord> d_position;     // Not a vector, just one Coord
    Data<sofa::type::vector<sofa::type::Vec3d>> d_velocity;
    Data<int> d_button1;
    Data<sofa::type::vector<sofa::type::Vec3d>> d_targetForce;
    Data<double> d_scale;
    Data<sofa::type::Vec3d> d_positionOffset;
    Data<double> d_k;
    Data<double> d_d;
    Data<double> d_dampingForce;
    sofa::core::objectmodel::SingleLink<SOFAHapticDevice, sofa::component::haptics::ForceFeedback,sofa::core::objectmodel::BaseContext::SearchRoot> l_forceFeedback;

    // --- Swept-ghost anti-tunneling ---
    // Clamps the ghost target when its motion would cross geometry that discrete
    // proximity detection (LocalMinDistance) would miss between two steps.
    Data<bool> d_enableSweep;      ///< enable the swept-segment tunneling guard
    Data<bool> d_frontFaceOnly;    ///< only block front-facing (outward) surfaces (default true: prevents getting trapped inside)
    Data<bool> d_sweepDeformable;  ///< also clamp against deformable/moving obstacles (default false: preserves denting)
    Data<double> d_sweepMargin;    ///< LEGACY (unused): superseded by sweepPenetration
    Data<double> d_sweepPenetration; ///< how far past a surface the ghost may sit; sets contact normal force -> SOFA friction grip
    Data<int> d_sweepHitCount;     ///< read-only: number of frames a clamp fired

    // --- Velocity-scaled look-ahead (predictive contacts) ---
    // Inflate the collision alarmDistance with tool speed so surfaces the tool is
    // approaching get pre-loaded into the LCP (as inert, zero-force rows) before
    // arrival; the 1 kHz loop then ramps force in smoothly. contactDistance is left
    // fixed, so the "solid wall" threshold does not move.
    Data<bool> d_lookAhead;        ///< enable velocity-scaled alarmDistance
    Data<double> d_lookAheadGain;  ///< added alarm = gain * per-frame device motion
    Data<double> d_lookAheadMax;   ///< cap on the added alarm distance (bounds LCP growth)
    Data<double> d_currentAlarm;   ///< read-only: current alarmDistance in effect
    sofa::core::objectmodel::SingleLink<SOFAHapticDevice,
        sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>,
        sofa::core::objectmodel::BaseLink::FLAG_STOREPATH | sofa::core::objectmodel::BaseLink::FLAG_STRONGLINK> l_sweepPoints;

    sofa::component::haptics::ForceFeedback* m_forceFeedback = nullptr;
    // This allows the XML to point to the instrument's MechanicalObject
    // sofa::core::objectmodel::SingleLink<SOFAHapticDevice, sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3dTypes>, sofa::core::objectmodel::BaseContext::SearchRoot> l_instrumentMO;

    // Pointer for fast access during the simulation loop
    // sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3dTypes>* m_instrumentMO = nullptr;

    SOFAHapticDevice();
    virtual ~SOFAHapticDevice();
    void cleanup();

    void init() override;
    void reinit() override;
    void reset() override;

    // CHANGE 4: The correct virtual function name in modern SOFA
    // It takes "const double" for the timestep (dt)
    //void onBeginAnimationStep(const double dt) override;
    void handleEvent(sofa::core::objectmodel::Event* event) override;

private:
    // Static environment mesh + its octree. The octree only borrows pointers,
    // so triangles/positions are owned copies; unique_ptr because
    // TriangleOctreeRoot is neither copyable nor movable (nodes back-point to it).
    struct StaticObstacle
    {
        sofa::helper::TriangleOctreeRoot::SeqTriangles triangles;
        sofa::helper::TriangleOctreeRoot::VecCoord positions;
        sofa::helper::TriangleOctreeRoot octree;
    };

    typedef sofa::component::collision::geometry::TriangleCollisionModel<sofa::defaulttype::Vec3Types> TriangleModel3;

    std::vector<std::unique_ptr<StaticObstacle>> m_staticObstacles;
    std::vector<TriangleModel3*> m_deformableObstacles; // queried brute-force on live positions
    // Resolved sweep-origin source: the explicit link, or auto-found tool collision state.
    sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>* m_sweepState = nullptr;
    bool m_obstaclesBuilt = false;  // lazy build on first animation step
    bool m_sweepInitialized = false;
    bool m_wasClamped = false;      // transition-only logging
    // CLEAN (surface-anchored, un-penetrated) proxy from last frame. Keeping this
    // free of the penetration offset is what stops the offset from integrating.
    sofa::type::Vec3d m_prevGhost;
    // This frame's bounded penetration offset; applied only when writing d_position.
    sofa::type::Vec3d m_penetrationOffset;

    // Velocity-scaled look-ahead
    sofa::core::collision::Intersection* m_intersection = nullptr; // scene proximity component
    double m_baseAlarm = 0.0;       // scene-configured alarmDistance, captured once
    sofa::type::Vec3d m_prevRawTarget; // previous raw device position (SOFA units)
    double m_lookAheadExtra = 0.0;  // EMA-smoothed added alarm distance
    bool m_alarmInflated = false;   // currently overriding alarmDistance (restore on stop/toggle)

    void updateLookAhead(const sofa::type::Vec3d& rawTarget);

    // Velocity-biased detection: push this frame's travel to the intersection
    // component so it can reach ahead of the tool. Resolved in init(); null if the
    // scene uses stock LocalMinDistance.
    sofa::component::collision::detection::intersection::VelocityBiasedDistance* m_velBias = nullptr;
    void updateVelocityBias(const sofa::type::Vec3d& rawDelta);

    void buildObstacleLists();
    void gatherSweepOrigins(std::vector<sofa::type::Vec3d>& origins);
    // Earliest hit along delta from any origin (advanced by 'advance'). Returns
    // true with the hit fraction t in (0,1] and the unit surface normal.
    bool sweepQueryNearest(const std::vector<sofa::type::Vec3d>& origins,
                           const sofa::type::Vec3d& advance,
                           const sofa::type::Vec3d& delta,
                           double& tHit, sofa::type::Vec3d& normal);
    // God-object proxy descent: move the ghost toward target, stopping at
    // static surfaces and sliding the remainder tangentially.
    sofa::type::Vec3d applySweep(const sofa::type::Vec3d& target);
};

} // namespace
