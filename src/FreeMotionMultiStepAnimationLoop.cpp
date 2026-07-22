#include "FreeMotionMultiStepAnimationLoop.h"
#include "HapticDriver.h"  // For GetPosition, GetOrientation

#include <sofa/core/ObjectFactory.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/core/behavior/MultiVec.h>
#include <sofa/core/behavior/ConstraintSolver.h>
#include <sofa/component/constraint/lagrangian/solver/GenericConstraintSolver.h>
#include <sofa/defaulttype/RigidTypes.h>

#include <sofa/helper/ScopedAdvancedTimer.h>
#include <sofa/simulation/BehaviorUpdatePositionVisitor.h>
#include <sofa/simulation/MechanicalOperations.h>
#include <sofa/simulation/VectorOperations.h>
#include <sofa/simulation/AnimateBeginEvent.h>
#include <sofa/simulation/AnimateEndEvent.h>
#include <sofa/simulation/PropagateEventVisitor.h>
#include <sofa/simulation/UpdateContextVisitor.h>
#include <sofa/simulation/UpdateMappingVisitor.h>
#include <sofa/simulation/UpdateMappingEndEvent.h>
#include <sofa/simulation/UpdateBoundingBoxVisitor.h>
#include <sofa/simulation/UpdateInternalDataVisitor.h>
#include <sofa/simulation/CollisionVisitor.h>
#include <sofa/simulation/SolveVisitor.h>

#include <sofa/simulation/mechanicalvisitor/MechanicalVInitVisitor.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalBeginIntegrationVisitor.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalVOpVisitor.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalComputeGeometricStiffness.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalEndIntegrationVisitor.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalResetConstraintVisitor.h>
#include <sofa/simulation/mechanicalvisitor/MechanicalPropagateOnlyPositionVisitor.h>

using sofa::simulation::mechanicalvisitor::MechanicalVInitVisitor;
using sofa::simulation::mechanicalvisitor::MechanicalBeginIntegrationVisitor;
using sofa::simulation::mechanicalvisitor::MechanicalVOpVisitor;
using sofa::simulation::mechanicalvisitor::MechanicalComputeGeometricStiffness;
using sofa::simulation::mechanicalvisitor::MechanicalEndIntegrationVisitor;
using sofa::simulation::mechanicalvisitor::MechanicalResetConstraintVisitor;

namespace sofa::component::animationloop
{

using namespace core::behavior;
using namespace sofa::simulation;
using sofa::helper::ScopedAdvancedTimer;

FreeMotionMultiStepAnimationLoop::FreeMotionMultiStepAnimationLoop()
    : d_collisionSteps(initData(&d_collisionSteps, 4u, "collisionSteps",
        "Number of collision substeps per frame for higher frequency haptic updates"))
{
}

void FreeMotionMultiStepAnimationLoop::step(const sofa::core::ExecParams* params, SReal dt)
{
    auto node = dynamic_cast<sofa::simulation::Node*>(this->l_node.get());

    if (dt == 0)
        dt = node->getDt();

    const double startTime = node->getTime();
    const unsigned int nCollisionSteps = d_collisionSteps.getValue();

    simulation::common::VectorOperations vop(params, node);
    simulation::common::MechanicalOperations mop(params, getContext());

    MultiVecCoord pos(&vop, core::vec_id::write_access::position);
    MultiVecDeriv vel(&vop, core::vec_id::write_access::velocity);
    MultiVecCoord freePos(&vop, core::vec_id::write_access::freePosition);
    MultiVecDeriv freeVel(&vop, core::vec_id::write_access::freeVelocity);

    core::ConstraintParams cparams(*params);
    cparams.setX(freePos);
    cparams.setV(freeVel);
    cparams.setDx(l_constraintSolver->getDx());
    cparams.setLambda(l_constraintSolver->getLambda());
    cparams.setOrder(d_solveVelocityConstraintFirst.getValue()
        ? core::ConstraintOrder::VEL : core::ConstraintOrder::POS_AND_VEL);

    MultiVecDeriv dx(&vop, core::vec_id::write_access::dx);
    dx.realloc(&vop, !d_threadSafeVisitor.getValue(), true);

    MultiVecDeriv df(&vop, core::vec_id::write_access::dforce);
    df.realloc(&vop, !d_threadSafeVisitor.getValue(), true);

    // Initialize free position/velocity vectors (required for constraint-based response)
    {
        SCOPED_TIMER("MechanicalVInitVisitor");
        MechanicalVInitVisitor<core::V_COORD>(params, core::vec_id::write_access::freePosition,
            core::vec_id::read_access::position, true).execute(node);
        MechanicalVInitVisitor<core::V_DERIV>(params, core::vec_id::write_access::freeVelocity,
            core::vec_id::read_access::velocity, true).execute(node);
    }

    // Register lambda in total forces
    for (auto* state : node->getTreeObjects<sofa::core::BaseState>())
    {
        state->addToTotalForces(cparams.lambda().getId(state));
    }

    // AnimateBeginEvent (once per frame)
    {
        SCOPED_TIMER("AnimateBeginEvent");
        AnimateBeginEvent ev(dt);
        PropagateEventVisitor act(params, &ev);
        node->execute(act);
    }

    // Update behaviors
    {
        SCOPED_TIMER("UpdatePosition");
        BehaviorUpdatePositionVisitor beh(params, dt);
        node->execute(&beh);
    }

    {
        SCOPED_TIMER("updateInternalData");
        UpdateInternalDataVisitor iud(params);
        node->execute(&iud);
    }

    // Begin integration
    MechanicalBeginIntegrationVisitor beginVisitor(params, dt);
    node->execute(&beginVisitor);

    // Geometric stiffness from previous lambda
    {
        SCOPED_TIMER("lambdaMultInvDt");
        MechanicalVOpVisitor lambdaMultInvDt(params, cparams.lambda(),
            sofa::core::ConstMultiVecId::null(), cparams.lambda(), 1.0 / dt);
        lambdaMultInvDt.setMapped(true);
        node->executeVisitor(&lambdaMultInvDt);
    }

    {
        SCOPED_TIMER("MechanicalComputeGeometricStiffness");
        MechanicalComputeGeometricStiffness geometricStiffnessVisitor(&mop.mparams, cparams.lambda());
        node->executeVisitor(&geometricStiffnessVisitor);
    }

    // Compute free motion ONCE (physics integration without constraints)
    {
        SCOPED_TIMER("FreeMotion");
        simulation::SolveVisitor freeMotion(params, dt, true, d_parallelODESolving.getValue());
        node->execute(&freeMotion);
    }

    mop.projectResponse(freeVel);
    mop.propagateDx(freeVel, true);

    if (cparams.constOrder() == sofa::core::ConstraintOrder::POS ||
        cparams.constOrder() == sofa::core::ConstraintOrder::POS_AND_VEL)
    {
        SCOPED_TIMER("freePosEqPosPlusFreeVelDt");
        MechanicalVOpVisitor freePosEqPosPlusFreeVelDt(params, freePos, pos, freeVel, dt);
        freePosEqPosPlusFreeVelDt.setMapped(true);
        node->executeVisitor(&freePosEqPosPlusFreeVelDt);
    }

    // === COLLISION SUBSTEPS ===
    // Run collision detection + constraint solving N times for fresher haptic data

    // Find HaplyMO (device position holder) and Instrument for position updates
    sofa::core::behavior::BaseMechanicalState* haplyMO = nullptr;
    sofa::core::behavior::BaseMechanicalState* instrumentMO = nullptr;

    // Search for HaplyMO by name
    node->getContext()->get(haplyMO, "HaplyMO");

    // Search for instrument state - look in Instrument node
    auto* instrumentNode = node->getChild("Instrument");
    if (instrumentNode)
    {
        instrumentNode->getContext()->get(instrumentMO, "instrumentState");
    }

    for (unsigned int step = 0; step < nCollisionSteps; ++step)
    {
        SCOPED_TIMER("CollisionSubstep");

        // === FRESH DEVICE POSITION SAMPLING ===
        // Read current position from hardware (updated at 1000Hz by haptic thread)
        if (haplyMO)
        {
            double x, y, z;
            GetPosition(&x, &y, &z);

            double rx, ry, rz;
            GetOrientation(&rx, &ry, &rz);

            // Update HaplyMO position with fresh hardware data
            auto* rigidMO = dynamic_cast<sofa::core::behavior::MechanicalState<sofa::defaulttype::Rigid3Types>*>(haplyMO);
            if (rigidMO)
            {
                // Get write access to position
                auto* posData = rigidMO->write(sofa::core::vec_id::write_access::position);
                if (posData)
                {
                    auto& posVec = *posData->beginEdit();
                    if (!posVec.empty())
                    {
                        posVec[0].getCenter() = sofa::type::Vec3d(x, y, z);
                    }
                    posData->endEdit();
                }

                // Also update free position for constraint-based collision
                auto* freePosData = rigidMO->write(sofa::core::vec_id::write_access::freePosition);
                if (freePosData)
                {
                    auto& freePosVec = *freePosData->beginEdit();
                    if (!freePosVec.empty())
                    {
                        freePosVec[0].getCenter() = sofa::type::Vec3d(x, y, z);
                    }
                    freePosData->endEdit();
                }
            }

            // NOTE: We only update HaplyMO (the device target position)
            // We do NOT directly overwrite the instrument position - that would
            // fight against the spring coupling and break the haptic feel.
            // The spring will naturally pull the instrument toward the updated HaplyMO.
        }

        // Reset constraints for fresh detection
        MechanicalResetConstraintVisitor(&cparams).execute(node);

        // Collision detection (now with updated positions!)
        {
            SCOPED_TIMER("CollisionDetection");
            computeCollision(params);
        }

        // Solve constraints
        if (l_constraintSolver)
        {
            SCOPED_TIMER("ConstraintSolver");

            if (cparams.constOrder() == core::ConstraintOrder::VEL)
            {
                l_constraintSolver->solveConstraint(&cparams, vel);
                pos.eq(pos, vel, dt / nCollisionSteps);
            }
            else
            {
                l_constraintSolver->solveConstraint(&cparams, pos, vel);
            }

            MultiVecDeriv cdx(&vop, l_constraintSolver->getDx());
            mop.projectResponse(cdx);
            mop.propagateDx(cdx, true);
        }

        // Fire AnimateEndEvent after each substep
        // This allows FastLCPForceFeedback to capture fresh constraint data
        {
            SCOPED_TIMER("AnimateEndEvent");
            AnimateEndEvent ev(dt / nCollisionSteps);
            PropagateEventVisitor act(params, &ev);
            node->execute(act);
        }
    }

    // End integration
    MechanicalEndIntegrationVisitor endVisitor(params, dt);
    node->execute(&endVisitor);

    {
        SCOPED_TIMER("ProjectAndPropagateXAndV");
        mop.projectPositionAndVelocity(pos, vel);
        mop.propagateXAndV(pos, vel);
    }

    node->setTime(startTime + dt);
    node->execute<UpdateSimulationContextVisitor>(params);

    // Update mappings
    {
        SCOPED_TIMER("UpdateMapping");
        node->execute<UpdateMappingVisitor>(params);
        {
            UpdateMappingEndEvent ev(dt);
            PropagateEventVisitor act(params, &ev);
            node->execute(act);
        }
    }

    if (d_computeBoundingBox.getValue())
    {
        SCOPED_TIMER("UpdateBBox");
        node->execute<UpdateBoundingBoxVisitor>(params);
    }
}

// Registration
void registerFreeMotionMultiStepAnimationLoop(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(sofa::core::ObjectRegistrationData(
        "FreeMotion animation loop with collision substeps for higher frequency haptic updates.")
        .add<FreeMotionMultiStepAnimationLoop>());
}

} // namespace sofa::component::animationloop
