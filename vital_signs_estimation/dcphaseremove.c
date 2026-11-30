#include <dcphaseremove.h>

/***************************************************************************************************************
 *                                           DESCRIPTION 
 * Removes the DC offset along phase axis in real time via running mean.
 *
 ***************************************************************************************************************/

float DCPhaseRemove(float *inputPhase, phaseRemoveState *state){
    if (!state->initialized){
        state->runningMean = *inputPhase;
        state->initialized = 1;
        return 0.0f;
    } else {
        state->runningMean += 0.0025 * (*inputPhase - state->runningMean); // 0.025 is the steepness factor 
        return *inputPhase - state->runningMean;                           // Can be adjusted, but 0.025 works well
    }
}
