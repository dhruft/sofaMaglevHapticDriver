#pragma once

#include <sofa/component/haptics/LCPForceFeedback.h>
#include <sofa/simulation/AnimateEndEvent.h>

namespace sofa::component::haptics
{

/**
 * Fast LCP force feedback that updates constraint buffers on AnimateEndEvent.
 * When used with FreeMotionMultiStepAnimationLoop, this allows the haptic thread
 * to receive constraint updates at higher frequency (N times per frame where N
 * is the number of collision substeps), reducing pop-through when interacting
 * with meshes.
 */
template <class TDataTypes>
class FastLCPForceFeedback : public LCPForceFeedback<TDataTypes>
{
public:
    SOFA_CLASS(SOFA_TEMPLATE(FastLCPForceFeedback, TDataTypes),
               SOFA_TEMPLATE(LCPForceFeedback, TDataTypes));

    typedef LCPForceFeedback<TDataTypes> Inherited;
    typedef typename Inherited::DataTypes DataTypes;
    typedef typename Inherited::VecCoord VecCoord;
    typedef typename Inherited::VecDeriv VecDeriv;
    typedef typename Inherited::MatrixDeriv MatrixDeriv;
    typedef typename Inherited::MatrixDerivRowConstIterator MatrixDerivRowConstIterator;

protected:
    FastLCPForceFeedback();

public:
    void handleEvent(sofa::core::objectmodel::Event *event) override;
};

#if !defined(FASTLCPFORCEFEEDBACK_CPP)
extern template class FastLCPForceFeedback<sofa::defaulttype::Vec1Types>;
extern template class FastLCPForceFeedback<sofa::defaulttype::Rigid3Types>;
#endif

} // namespace sofa::component::haptics
