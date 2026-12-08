/* Simscape target specific file.
 * This file is generated for the Simscape network associated with the solver block 'dual_arm_description_elfin3/Solver Configuration'.
 */

#include <math.h>
#include <string.h>
#include "pm_std.h"
#include "sm_std.h"
#include "ne_std.h"
#include "ne_dae.h"
#include "sm_ssci_run_time_errors.h"
#include "sm_RuntimeDerivedValuesBundle.h"
#include "dual_arm_description_elfin3_ac3677bf_1_geometries.h"

PmfMessageId dual_arm_description_elfin3_ac3677bf_1_compOutputs(const
  RuntimeDerivedValuesBundle *rtdv, const double *state, const int *modeVector,
  const double *input, const double *inputDot, const double *inputDdot, const
  double *discreteState, double *output, NeuDiagnosticManager *neDiagMgr)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  (void) rtdvd;
  (void) rtdvi;
  (void) modeVector;
  (void) input;
  (void) inputDot;
  (void) inputDdot;
  (void) discreteState;
  (void) neDiagMgr;
  output[0] = state[0];
  output[1] = state[1];
  output[2] = state[2];
  output[3] = state[3];
  output[4] = state[4];
  output[5] = state[5];
  output[6] = state[6];
  output[7] = state[7];
  output[8] = state[8];
  output[9] = state[9];
  output[10] = state[10];
  output[11] = state[11];
  output[12] = state[12];
  output[13] = state[13];
  output[14] = state[14];
  output[15] = state[15];
  output[16] = state[16];
  output[17] = state[17];
  output[18] = state[18];
  output[19] = state[19];
  output[20] = state[20];
  output[21] = state[21];
  output[22] = state[22];
  output[23] = state[23];
  return NULL;
}
