#define FASTLCPFORCEFEEDBACK_CPP

#include "FastLCPForceFeedback.h"
#include <sofa/core/ObjectFactory.h>
#include <sofa/component/constraint/lagrangian/solver/ConstraintSolverImpl.h>

namespace sofa::component::haptics
{

template <class TDataTypes>
FastLCPForceFeedback<TDataTypes>::FastLCPForceFeedback()
    : Inherited()
{
}

template <class TDataTypes>
void FastLCPForceFeedback<TDataTypes>::handleEvent(sofa::core::objectmodel::Event *event)
{
    // Listen to AnimateEndEvent (fires after each collision substep)
    if (!sofa::simulation::AnimateEndEvent::checkEventType(event))
        return;

    if (!this->constraintSolver)
        return;

    if (!this->mState)
        return;

    sofa::component::constraint::lagrangian::solver::ConstraintProblem* new_cp =
        this->constraintSolver->getConstraintProblem();

    if (!new_cp)
        return;

    // Find available buffer (triple buffering)
    unsigned char buf_index = 0;
    const unsigned char cbuf_index = this->mCurBufferId;
    const unsigned char nbuf_index = this->mNextBufferId;

    if (buf_index == cbuf_index || buf_index == nbuf_index)
    {
        buf_index++;
        if (buf_index == cbuf_index || buf_index == nbuf_index)
            buf_index++;
    }

    // Update constraint data in buffer
    MatrixDeriv& constraints = this->mConstraints[buf_index];
    VecCoord& val = this->mVal[buf_index];

    this->mCP[buf_index] = new_cp;
    val = this->mState->read(sofa::core::vec_id::write_access::freePosition)->getValue();

    constraints.clear();
    const MatrixDeriv& c = this->mState->read(
        sofa::core::vec_id::read_access::constraintJacobian)->getValue();

    for (auto rowIt = c.begin(); rowIt != c.end(); ++rowIt)
    {
        constraints.addLine(rowIt.index(), rowIt.row());
    }
    constraints.compress();

    // Signal buffer is ready
    this->mNextBufferId = buf_index;

    // Lock constraint problem for thread safety
    if (this->mIsCuBufferInUse)
        this->constraintSolver->lockConstraintProblem(this,
            this->mCP[this->mCurBufferId], this->mCP[this->mNextBufferId]);
    else
        this->constraintSolver->lockConstraintProblem(this, this->mCP[this->mNextBufferId]);
}

// Registration
void registerFastLCPForceFeedback(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(sofa::core::ObjectRegistrationData(
        "Fast LCP force feedback - updates on AnimateEndEvent for higher frequency constraint updates with FreeMotionMultiStepAnimationLoop.")
        .add< FastLCPForceFeedback<sofa::defaulttype::Vec1Types> >()
        .add< FastLCPForceFeedback<sofa::defaulttype::Rigid3Types> >());
}

// Explicit template instantiations
template class FastLCPForceFeedback<sofa::defaulttype::Vec1Types>;
template class FastLCPForceFeedback<sofa::defaulttype::Rigid3Types>;

} // namespace sofa::component::haptics
