#pragma once

#include <sofa/component/animationloop/FreeMotionAnimationLoop.h>

namespace sofa::component::animationloop
{

/**
 * Animation loop that combines FreeMotionAnimationLoop with collision substeps.
 *
 * This loop runs multiple collision detection + constraint solving cycles per frame,
 * allowing haptic force feedback to receive fresher constraint data. Each substep
 * fires AnimateEndEvent that FastLCPForceFeedback can respond to.
 *
 * Physics integration (ODE solving) runs once per frame.
 * Collision detection + constraint solving runs N times per frame.
 */
class FreeMotionMultiStepAnimationLoop : public FreeMotionAnimationLoop
{
public:
    SOFA_CLASS(FreeMotionMultiStepAnimationLoop, FreeMotionAnimationLoop);

    Data<unsigned int> d_collisionSteps; ///< Number of collision substeps per frame

protected:
    FreeMotionMultiStepAnimationLoop();

public:
    void step(const sofa::core::ExecParams* params, SReal dt) override;
};

} // namespace sofa::component::animationloop
