//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: dual_arm_description_elfin3.cpp
//
// Code generated for Simulink model 'dual_arm_description_elfin3'.
//
// Model version                  : 1.12
// Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
// C/C++ source code generated on : Tue Sep 22 17:39:41 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Windows64)
// Code generation objectives: Unspecified
// Validation result: Not run
//
#include "dual_arm_description_elfin3.h"
#include "rtwtypes.h"
#include <cstring>
#include <stddef.h>
#include "dual_arm_description_elfin3_private.h"

// System initialize for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_elfin_Init(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, DW_dual_arm_description_elf_f_T *localDW)
{
  NeModelParameters modelParameters;
  NeModelParameters modelParameters_0;
  NeslSimulationData *tmp_1;
  NeslSimulator *tmp;
  NeuDiagnosticManager *diagnosticManager;
  NeuDiagnosticTree *diagnosticTree;
  NeuDiagnosticTree *diagnosticTree_0;
  char *msg;
  char *msg_0;
  real_T tmp_2;
  int32_T tmp_3;
  boolean_T tmp_0;

  // Start for SimscapeExecutionBlock: '<S99>/STATE_1'
  tmp = nesl_lease_simulator(
    "dual_arm_description_elfin3/Solver Configuration_1", 0, 0);
  localDW->STATE_1_Simulator = (void *)tmp;
  tmp_0 = pointer_is_null(localDW->STATE_1_Simulator);
  if (tmp_0) {
    dual_arm_description_elfin3_ac3677bf_1_gateway();
    tmp = nesl_lease_simulator(
      "dual_arm_description_elfin3/Solver Configuration_1", 0, 0);
    localDW->STATE_1_Simulator = (void *)tmp;
  }

  ;
  tmp_1 = nesl_create_simulation_data();
  localDW->STATE_1_SimData = (void *)tmp_1;
  diagnosticManager = rtw_create_diagnostics();
  localDW->STATE_1_DiagMgr = (void *)diagnosticManager;
  modelParameters.mSolverType = NE_SOLVER_TYPE_ODE;
  modelParameters.mSolverAbsTol = 0.001;
  modelParameters.mSolverRelTol = 0.001;
  modelParameters.mSolverModifyAbsTol = NE_MODIFY_ABS_TOL_NO;
  modelParameters.mStartTime = 0.0;
  modelParameters.mLoadInitialState = false;
  modelParameters.mUseSimState = false;
  modelParameters.mLinTrimCompile = false;
  modelParameters.mLoggingMode = SSC_LOGGING_OFF;
  modelParameters.mRTWModifiedTimeStamp = 7.11970747E+8;
  modelParameters.mUseModelRefSolver = false;
  tmp_2 = 0.001;
  modelParameters.mSolverTolerance = tmp_2;
  tmp_2 = 0.001;
  modelParameters.mFixedStepSize = tmp_2;
  tmp_0 = false;
  modelParameters.mVariableStepSolver = tmp_0;
  tmp_0 = false;
  modelParameters.mIsUsingODEN = tmp_0;
  modelParameters.mZcDisabled = true;
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr);
  diagnosticTree = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_3 = nesl_initialize_simulator(static_cast<NeslSimulator *>
    (localDW->STATE_1_Simulator), &modelParameters, diagnosticManager);
  if (tmp_3 != 0) {
    tmp_0 = error_buffer_is_empty(rtmGetErrorStatus
      (dual_arm_description_elfin3_M));
    if (tmp_0) {
      msg = rtw_diagnostics_msg(diagnosticTree);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg);
    }
  }

  // End of Start for SimscapeExecutionBlock: '<S99>/STATE_1'

  // Start for SimscapeExecutionBlock: '<S99>/OUTPUT_1_0'
  tmp = nesl_lease_simulator(
    "dual_arm_description_elfin3/Solver Configuration_1", 1, 0);
  localDW->OUTPUT_1_0_Simulator = (void *)tmp;
  tmp_0 = pointer_is_null(localDW->OUTPUT_1_0_Simulator);
  if (tmp_0) {
    dual_arm_description_elfin3_ac3677bf_1_gateway();
    tmp = nesl_lease_simulator(
      "dual_arm_description_elfin3/Solver Configuration_1", 1, 0);
    localDW->OUTPUT_1_0_Simulator = (void *)tmp;
  }

  ;
  tmp_1 = nesl_create_simulation_data();
  localDW->OUTPUT_1_0_SimData = (void *)tmp_1;
  diagnosticManager = rtw_create_diagnostics();
  localDW->OUTPUT_1_0_DiagMgr = (void *)diagnosticManager;
  modelParameters_0.mSolverType = NE_SOLVER_TYPE_ODE;
  modelParameters_0.mSolverAbsTol = 0.001;
  modelParameters_0.mSolverRelTol = 0.001;
  modelParameters_0.mSolverModifyAbsTol = NE_MODIFY_ABS_TOL_NO;
  modelParameters_0.mStartTime = 0.0;
  modelParameters_0.mLoadInitialState = false;
  modelParameters_0.mUseSimState = false;
  modelParameters_0.mLinTrimCompile = false;
  modelParameters_0.mLoggingMode = SSC_LOGGING_OFF;
  modelParameters_0.mRTWModifiedTimeStamp = 7.11970747E+8;
  modelParameters_0.mUseModelRefSolver = false;
  tmp_2 = 0.001;
  modelParameters_0.mSolverTolerance = tmp_2;
  tmp_2 = 0.001;
  modelParameters_0.mFixedStepSize = tmp_2;
  tmp_0 = false;
  modelParameters_0.mVariableStepSolver = tmp_0;
  tmp_0 = false;
  modelParameters_0.mIsUsingODEN = tmp_0;
  modelParameters_0.mZcDisabled = true;
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->OUTPUT_1_0_DiagMgr);
  diagnosticTree_0 = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_3 = nesl_initialize_simulator(static_cast<NeslSimulator *>
    (localDW->OUTPUT_1_0_Simulator), &modelParameters_0, diagnosticManager);
  if (tmp_3 != 0) {
    tmp_0 = error_buffer_is_empty(rtmGetErrorStatus
      (dual_arm_description_elfin3_M));
    if (tmp_0) {
      msg_0 = rtw_diagnostics_msg(diagnosticTree_0);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg_0);
    }
  }

  // End of Start for SimscapeExecutionBlock: '<S99>/OUTPUT_1_0'
}

// Outputs for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_elfin3(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, const real_T rtu_tau_Inport[12], real_T
  rty_qOutport[12], real_T rty_dqOutport[12], B_dual_arm_description_elfi_c_T
  *localB, DW_dual_arm_description_elf_f_T *localDW,
  X_dual_arm_description_elfi_n_T *localX)
{
  NeslSimulationData *simulationData;
  NeuDiagnosticManager *diagnosticManager;
  NeuDiagnosticTree *diagnosticTree;
  NeuDiagnosticTree *diagnosticTree_0;
  char *msg;
  char *msg_0;
  real_T tmp_5[72];
  real_T tmp_1[48];
  real_T rtb_OUTPUT_1_0[24];
  real_T rtb_RESHAPE;
  real_T rtb_RESHAPE_g;
  real_T rtb_RESHAPE_gx;
  real_T rtb_RESHAPE_i;
  real_T rtb_RESHAPE_ls;
  real_T rtb_RESHAPE_m;
  real_T rtb_RESHAPE_m1;
  real_T rtb_RESHAPE_me;
  real_T rtb_RESHAPE_n;
  real_T rtb_RESHAPE_p;
  int32_T tmp_3;
  int_T tmp_6[14];
  int_T tmp_2[13];
  boolean_T tmp;
  boolean_T tmp_0;
  boolean_T tmp_4;

  // SimscapeExecutionBlock: '<S99>/STATE_1' incorporates:
  //   SimscapeExecutionBlock: '<S99>/OUTPUT_1_0'

  simulationData = static_cast<NeslSimulationData *>(localDW->STATE_1_SimData);
  rtb_RESHAPE_ls = (*(dual_arm_description_elfin3_M->timingBridge->
                      taskTime
                      [dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0]]));
  rtb_RESHAPE = rtb_RESHAPE_ls;
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &rtb_RESHAPE;
  simulationData->mData->mContStates.mN = 24;
  simulationData->mData->mContStates.mX =
    &localX->dual_arm_description_elfin3l_el[0];
  simulationData->mData->mDiscStates.mN = 0;
  simulationData->mData->mDiscStates.mX = &localDW->STATE_1_Discrete;
  simulationData->mData->mModeVector.mN = 0;
  simulationData->mData->mModeVector.mX = &localDW->STATE_1_Modes;
  tmp = false;
  simulationData->mData->mFoundZcEvents = tmp;
  tmp = rtmIsMajorTimeStep(dual_arm_description_elfin3_M);
  simulationData->mData->mIsMajorTimeStep = tmp;
  tmp_0 = false;
  simulationData->mData->mIsSolverAssertCheck = tmp_0;
  simulationData->mData->mIsSolverCheckingCIC = false;
  tmp_0 = rtsiIsSolverComputingJacobian
    (dual_arm_description_elfin3_M->solverInfo);
  simulationData->mData->mIsComputingJacobian = tmp_0;
  simulationData->mData->mIsEvaluatingF0 = false;
  simulationData->mData->mIsSolverRequestingReset = false;
  tmp_0 = rtsiIsModeUpdateTimeStep(dual_arm_description_elfin3_M->solverInfo);
  simulationData->mData->mIsModeUpdateTimeStep = tmp_0;
  tmp_2[0] = 0;
  tmp_1[0] = localB->INPUT_11_1_1[0];
  tmp_1[1] = localB->INPUT_11_1_1[1];
  tmp_1[2] = localB->INPUT_11_1_1[2];
  tmp_1[3] = localB->INPUT_11_1_1[3];
  tmp_2[1] = 4;
  tmp_1[4] = localB->INPUT_1_1_1[0];
  tmp_1[5] = localB->INPUT_1_1_1[1];
  tmp_1[6] = localB->INPUT_1_1_1[2];
  tmp_1[7] = localB->INPUT_1_1_1[3];
  tmp_2[2] = 8;
  tmp_1[8] = localB->INPUT_2_1_1[0];
  tmp_1[9] = localB->INPUT_2_1_1[1];
  tmp_1[10] = localB->INPUT_2_1_1[2];
  tmp_1[11] = localB->INPUT_2_1_1[3];
  tmp_2[3] = 12;
  tmp_1[12] = localB->INPUT_5_1_1[0];
  tmp_1[13] = localB->INPUT_5_1_1[1];
  tmp_1[14] = localB->INPUT_5_1_1[2];
  tmp_1[15] = localB->INPUT_5_1_1[3];
  tmp_2[4] = 16;
  tmp_1[16] = localB->INPUT_6_1_1[0];
  tmp_1[17] = localB->INPUT_6_1_1[1];
  tmp_1[18] = localB->INPUT_6_1_1[2];
  tmp_1[19] = localB->INPUT_6_1_1[3];
  tmp_2[5] = 20;
  tmp_1[20] = localB->INPUT_7_1_1[0];
  tmp_1[21] = localB->INPUT_7_1_1[1];
  tmp_1[22] = localB->INPUT_7_1_1[2];
  tmp_1[23] = localB->INPUT_7_1_1[3];
  tmp_2[6] = 24;
  tmp_1[24] = localB->INPUT_8_1_1[0];
  tmp_1[25] = localB->INPUT_8_1_1[1];
  tmp_1[26] = localB->INPUT_8_1_1[2];
  tmp_1[27] = localB->INPUT_8_1_1[3];
  tmp_2[7] = 28;
  tmp_1[28] = localB->INPUT_9_1_1[0];
  tmp_1[29] = localB->INPUT_9_1_1[1];
  tmp_1[30] = localB->INPUT_9_1_1[2];
  tmp_1[31] = localB->INPUT_9_1_1[3];
  tmp_2[8] = 32;
  tmp_1[32] = localB->INPUT_10_1_1[0];
  tmp_1[33] = localB->INPUT_10_1_1[1];
  tmp_1[34] = localB->INPUT_10_1_1[2];
  tmp_1[35] = localB->INPUT_10_1_1[3];
  tmp_2[9] = 36;
  tmp_1[36] = localB->INPUT_12_1_1[0];
  tmp_1[37] = localB->INPUT_12_1_1[1];
  tmp_1[38] = localB->INPUT_12_1_1[2];
  tmp_1[39] = localB->INPUT_12_1_1[3];
  tmp_2[10] = 40;
  tmp_1[40] = localB->INPUT_3_1_1[0];
  tmp_1[41] = localB->INPUT_3_1_1[1];
  tmp_1[42] = localB->INPUT_3_1_1[2];
  tmp_1[43] = localB->INPUT_3_1_1[3];
  tmp_2[11] = 44;
  tmp_1[44] = localB->INPUT_4_1_1[0];
  tmp_1[45] = localB->INPUT_4_1_1[1];
  tmp_1[46] = localB->INPUT_4_1_1[2];
  tmp_1[47] = localB->INPUT_4_1_1[3];
  tmp_2[12] = 48;
  simulationData->mData->mInputValues.mN = 48;
  simulationData->mData->mInputValues.mX = &tmp_1[0];
  simulationData->mData->mInputOffsets.mN = 13;
  simulationData->mData->mInputOffsets.mX = &tmp_2[0];
  simulationData->mData->mOutputs.mN = 24;
  simulationData->mData->mOutputs.mX = &localB->STATE_1[0];
  simulationData->mData->mTolerances.mN = 0;
  simulationData->mData->mTolerances.mX = nullptr;
  simulationData->mData->mCstateHasChanged = false;
  rtb_RESHAPE_gx = (*(dual_arm_description_elfin3_M->timingBridge->
                      taskTime
                      [dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0]]));
  rtb_RESHAPE_me = rtb_RESHAPE_gx;
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &rtb_RESHAPE_me;
  simulationData->mData->mSampleHits.mN = 0;
  simulationData->mData->mSampleHits.mX = nullptr;
  simulationData->mData->mIsFundamentalSampleHit = false;
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr);
  diagnosticTree = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_3 = ne_simulator_method(static_cast<NeslSimulator *>
    (localDW->STATE_1_Simulator), NESL_SIM_OUTPUTS, simulationData,
    diagnosticManager);
  if (tmp_3 != 0) {
    tmp_4 = error_buffer_is_empty(rtmGetErrorStatus
      (dual_arm_description_elfin3_M));
    if (tmp_4) {
      msg = rtw_diagnostics_msg(diagnosticTree);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg);
    }
  }

  // End of SimscapeExecutionBlock: '<S99>/STATE_1'

  // SimscapeInputBlock: '<S99>/INPUT_11_1_1'
  localB->INPUT_11_1_1[0] = rtu_tau_Inport[0];
  localB->INPUT_11_1_1[1] = 0.0;
  localB->INPUT_11_1_1[2] = 0.0;
  localB->INPUT_11_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_1_1_1'
  localB->INPUT_1_1_1[0] = rtu_tau_Inport[1];
  localB->INPUT_1_1_1[1] = 0.0;
  localB->INPUT_1_1_1[2] = 0.0;
  localB->INPUT_1_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_2_1_1'
  localB->INPUT_2_1_1[0] = rtu_tau_Inport[2];
  localB->INPUT_2_1_1[1] = 0.0;
  localB->INPUT_2_1_1[2] = 0.0;
  localB->INPUT_2_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_5_1_1'
  localB->INPUT_5_1_1[0] = rtu_tau_Inport[3];
  localB->INPUT_5_1_1[1] = 0.0;
  localB->INPUT_5_1_1[2] = 0.0;
  localB->INPUT_5_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_6_1_1'
  localB->INPUT_6_1_1[0] = rtu_tau_Inport[4];
  localB->INPUT_6_1_1[1] = 0.0;
  localB->INPUT_6_1_1[2] = 0.0;
  localB->INPUT_6_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_7_1_1'
  localB->INPUT_7_1_1[0] = rtu_tau_Inport[5];
  localB->INPUT_7_1_1[1] = 0.0;
  localB->INPUT_7_1_1[2] = 0.0;
  localB->INPUT_7_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_8_1_1'
  localB->INPUT_8_1_1[0] = rtu_tau_Inport[6];
  localB->INPUT_8_1_1[1] = 0.0;
  localB->INPUT_8_1_1[2] = 0.0;
  localB->INPUT_8_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_9_1_1'
  localB->INPUT_9_1_1[0] = rtu_tau_Inport[7];
  localB->INPUT_9_1_1[1] = 0.0;
  localB->INPUT_9_1_1[2] = 0.0;
  localB->INPUT_9_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_10_1_1'
  localB->INPUT_10_1_1[0] = rtu_tau_Inport[8];
  localB->INPUT_10_1_1[1] = 0.0;
  localB->INPUT_10_1_1[2] = 0.0;
  localB->INPUT_10_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_12_1_1'
  localB->INPUT_12_1_1[0] = rtu_tau_Inport[9];
  localB->INPUT_12_1_1[1] = 0.0;
  localB->INPUT_12_1_1[2] = 0.0;
  localB->INPUT_12_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_3_1_1'
  localB->INPUT_3_1_1[0] = rtu_tau_Inport[10];
  localB->INPUT_3_1_1[1] = 0.0;
  localB->INPUT_3_1_1[2] = 0.0;
  localB->INPUT_3_1_1[3] = 0.0;

  // SimscapeInputBlock: '<S99>/INPUT_4_1_1'
  localB->INPUT_4_1_1[0] = rtu_tau_Inport[11];
  localB->INPUT_4_1_1[1] = 0.0;
  localB->INPUT_4_1_1[2] = 0.0;
  localB->INPUT_4_1_1[3] = 0.0;

  // SimscapeExecutionBlock: '<S99>/OUTPUT_1_0'
  simulationData = static_cast<NeslSimulationData *>(localDW->OUTPUT_1_0_SimData);
  rtb_RESHAPE_m1 = rtb_RESHAPE_ls;
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &rtb_RESHAPE_m1;
  simulationData->mData->mContStates.mN = 0;
  simulationData->mData->mContStates.mX = nullptr;
  simulationData->mData->mDiscStates.mN = 0;
  simulationData->mData->mDiscStates.mX = &localDW->OUTPUT_1_0_Discrete;
  simulationData->mData->mModeVector.mN = 0;
  simulationData->mData->mModeVector.mX = &localDW->OUTPUT_1_0_Modes;
  tmp_4 = false;
  simulationData->mData->mFoundZcEvents = tmp_4;
  simulationData->mData->mIsMajorTimeStep = tmp;
  tmp = false;
  simulationData->mData->mIsSolverAssertCheck = tmp;
  simulationData->mData->mIsSolverCheckingCIC = false;
  simulationData->mData->mIsComputingJacobian = false;
  simulationData->mData->mIsEvaluatingF0 = false;
  simulationData->mData->mIsSolverRequestingReset = false;
  simulationData->mData->mIsModeUpdateTimeStep = tmp_0;
  tmp_6[0] = 0;
  tmp_5[0] = localB->INPUT_11_1_1[0];
  tmp_5[1] = localB->INPUT_11_1_1[1];
  tmp_5[2] = localB->INPUT_11_1_1[2];
  tmp_5[3] = localB->INPUT_11_1_1[3];
  tmp_6[1] = 4;
  tmp_5[4] = localB->INPUT_1_1_1[0];
  tmp_5[5] = localB->INPUT_1_1_1[1];
  tmp_5[6] = localB->INPUT_1_1_1[2];
  tmp_5[7] = localB->INPUT_1_1_1[3];
  tmp_6[2] = 8;
  tmp_5[8] = localB->INPUT_2_1_1[0];
  tmp_5[9] = localB->INPUT_2_1_1[1];
  tmp_5[10] = localB->INPUT_2_1_1[2];
  tmp_5[11] = localB->INPUT_2_1_1[3];
  tmp_6[3] = 12;
  tmp_5[12] = localB->INPUT_5_1_1[0];
  tmp_5[13] = localB->INPUT_5_1_1[1];
  tmp_5[14] = localB->INPUT_5_1_1[2];
  tmp_5[15] = localB->INPUT_5_1_1[3];
  tmp_6[4] = 16;
  tmp_5[16] = localB->INPUT_6_1_1[0];
  tmp_5[17] = localB->INPUT_6_1_1[1];
  tmp_5[18] = localB->INPUT_6_1_1[2];
  tmp_5[19] = localB->INPUT_6_1_1[3];
  tmp_6[5] = 20;
  tmp_5[20] = localB->INPUT_7_1_1[0];
  tmp_5[21] = localB->INPUT_7_1_1[1];
  tmp_5[22] = localB->INPUT_7_1_1[2];
  tmp_5[23] = localB->INPUT_7_1_1[3];
  tmp_6[6] = 24;
  tmp_5[24] = localB->INPUT_8_1_1[0];
  tmp_5[25] = localB->INPUT_8_1_1[1];
  tmp_5[26] = localB->INPUT_8_1_1[2];
  tmp_5[27] = localB->INPUT_8_1_1[3];
  tmp_6[7] = 28;
  tmp_5[28] = localB->INPUT_9_1_1[0];
  tmp_5[29] = localB->INPUT_9_1_1[1];
  tmp_5[30] = localB->INPUT_9_1_1[2];
  tmp_5[31] = localB->INPUT_9_1_1[3];
  tmp_6[8] = 32;
  tmp_5[32] = localB->INPUT_10_1_1[0];
  tmp_5[33] = localB->INPUT_10_1_1[1];
  tmp_5[34] = localB->INPUT_10_1_1[2];
  tmp_5[35] = localB->INPUT_10_1_1[3];
  tmp_6[9] = 36;
  tmp_5[36] = localB->INPUT_12_1_1[0];
  tmp_5[37] = localB->INPUT_12_1_1[1];
  tmp_5[38] = localB->INPUT_12_1_1[2];
  tmp_5[39] = localB->INPUT_12_1_1[3];
  tmp_6[10] = 40;
  tmp_5[40] = localB->INPUT_3_1_1[0];
  tmp_5[41] = localB->INPUT_3_1_1[1];
  tmp_5[42] = localB->INPUT_3_1_1[2];
  tmp_5[43] = localB->INPUT_3_1_1[3];
  tmp_6[11] = 44;
  tmp_5[44] = localB->INPUT_4_1_1[0];
  tmp_5[45] = localB->INPUT_4_1_1[1];
  tmp_5[46] = localB->INPUT_4_1_1[2];
  tmp_5[47] = localB->INPUT_4_1_1[3];
  tmp_6[12] = 48;
  std::memcpy(&tmp_5[48], &localB->STATE_1[0], 24U * sizeof(real_T));
  tmp_6[13] = 72;
  simulationData->mData->mInputValues.mN = 72;
  simulationData->mData->mInputValues.mX = &tmp_5[0];
  simulationData->mData->mInputOffsets.mN = 14;
  simulationData->mData->mInputOffsets.mX = &tmp_6[0];
  simulationData->mData->mOutputs.mN = 24;
  simulationData->mData->mOutputs.mX = &rtb_OUTPUT_1_0[0];
  simulationData->mData->mTolerances.mN = 0;
  simulationData->mData->mTolerances.mX = nullptr;
  simulationData->mData->mCstateHasChanged = false;
  rtb_RESHAPE_m = rtb_RESHAPE_gx;
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &rtb_RESHAPE_m;
  simulationData->mData->mSampleHits.mN = 0;
  simulationData->mData->mSampleHits.mX = nullptr;
  simulationData->mData->mIsFundamentalSampleHit = false;
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->OUTPUT_1_0_DiagMgr);
  diagnosticTree_0 = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_3 = ne_simulator_method(static_cast<NeslSimulator *>
    (localDW->OUTPUT_1_0_Simulator), NESL_SIM_OUTPUTS, simulationData,
    diagnosticManager);
  if (tmp_3 != 0) {
    tmp = error_buffer_is_empty(rtmGetErrorStatus(dual_arm_description_elfin3_M));
    if (tmp) {
      msg_0 = rtw_diagnostics_msg(diagnosticTree_0);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg_0);
    }
  }

  // Reshape: '<S63>/RESHAPE'
  rtb_RESHAPE = rtb_OUTPUT_1_0[8];

  // Reshape: '<S64>/RESHAPE'
  rtb_RESHAPE_ls = rtb_OUTPUT_1_0[12];

  // Reshape: '<S65>/RESHAPE'
  rtb_RESHAPE_gx = rtb_OUTPUT_1_0[6];

  // SignalConversion generated from: '<Root>/qOutport' incorporates:
  //   Reshape: '<S66>/RESHAPE'

  rty_qOutport[0] = rtb_OUTPUT_1_0[0];

  // Reshape: '<S75>/RESHAPE'
  rtb_RESHAPE_me = rtb_OUTPUT_1_0[16];

  // Reshape: '<S80>/RESHAPE'
  rtb_RESHAPE_m1 = rtb_OUTPUT_1_0[18];

  // Reshape: '<S81>/RESHAPE'
  rtb_RESHAPE_m = rtb_OUTPUT_1_0[14];

  // Reshape: '<S82>/RESHAPE'
  rtb_RESHAPE_p = rtb_OUTPUT_1_0[10];

  // Reshape: '<S83>/RESHAPE'
  rtb_RESHAPE_i = rtb_OUTPUT_1_0[20];

  // Reshape: '<S84>/RESHAPE'
  rtb_RESHAPE_n = rtb_OUTPUT_1_0[22];

  // Reshape: '<S85>/RESHAPE'
  rtb_RESHAPE_g = rtb_OUTPUT_1_0[4];

  // SignalConversion generated from: '<Root>/qOutport' incorporates:
  //   Reshape: '<S86>/RESHAPE'

  rty_qOutport[1] = rtb_OUTPUT_1_0[2];
  rty_qOutport[2] = rtb_RESHAPE_g;
  rty_qOutport[3] = rtb_RESHAPE_gx;
  rty_qOutport[4] = rtb_RESHAPE;
  rty_qOutport[5] = rtb_RESHAPE_p;
  rty_qOutport[6] = rtb_RESHAPE_ls;
  rty_qOutport[7] = rtb_RESHAPE_m;
  rty_qOutport[8] = rtb_RESHAPE_me;
  rty_qOutport[9] = rtb_RESHAPE_m1;
  rty_qOutport[10] = rtb_RESHAPE_i;
  rty_qOutport[11] = rtb_RESHAPE_n;

  // Reshape: '<S67>/RESHAPE'
  rtb_RESHAPE = rtb_OUTPUT_1_0[9];

  // Reshape: '<S68>/RESHAPE'
  rtb_RESHAPE_g = rtb_OUTPUT_1_0[13];

  // Reshape: '<S69>/RESHAPE'
  rtb_RESHAPE_n = rtb_OUTPUT_1_0[7];

  // SignalConversion generated from: '<Root>/dqOutport' incorporates:
  //   Reshape: '<S70>/RESHAPE'

  rty_dqOutport[0] = rtb_OUTPUT_1_0[1];

  // Reshape: '<S71>/RESHAPE'
  rtb_RESHAPE_p = rtb_OUTPUT_1_0[17];

  // Reshape: '<S72>/RESHAPE'
  rtb_RESHAPE_m = rtb_OUTPUT_1_0[19];

  // Reshape: '<S73>/RESHAPE'
  rtb_RESHAPE_m1 = rtb_OUTPUT_1_0[15];

  // Reshape: '<S74>/RESHAPE'
  rtb_RESHAPE_me = rtb_OUTPUT_1_0[11];

  // Reshape: '<S76>/RESHAPE'
  rtb_RESHAPE_i = rtb_OUTPUT_1_0[21];

  // Reshape: '<S77>/RESHAPE'
  rtb_RESHAPE_gx = rtb_OUTPUT_1_0[23];

  // Reshape: '<S78>/RESHAPE'
  rtb_RESHAPE_ls = rtb_OUTPUT_1_0[5];

  // SignalConversion generated from: '<Root>/dqOutport' incorporates:
  //   Reshape: '<S79>/RESHAPE'

  rty_dqOutport[1] = rtb_OUTPUT_1_0[3];
  rty_dqOutport[2] = rtb_RESHAPE_ls;
  rty_dqOutport[3] = rtb_RESHAPE_n;
  rty_dqOutport[4] = rtb_RESHAPE;
  rty_dqOutport[5] = rtb_RESHAPE_me;
  rty_dqOutport[6] = rtb_RESHAPE_g;
  rty_dqOutport[7] = rtb_RESHAPE_m1;
  rty_dqOutport[8] = rtb_RESHAPE_p;
  rty_dqOutport[9] = rtb_RESHAPE_m;
  rty_dqOutport[10] = rtb_RESHAPE_i;
  rty_dqOutport[11] = rtb_RESHAPE_gx;
}

// Update for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_elf_Update(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX)
{
  NeslSimulationData *simulationData;
  NeuDiagnosticManager *diagnosticManager;
  NeuDiagnosticTree *diagnosticTree;
  char *msg;
  real_T tmp_0[48];
  real_T time;
  int32_T tmp_2;
  int_T tmp_1[13];
  boolean_T tmp;

  // Update for SimscapeExecutionBlock: '<S99>/STATE_1'
  simulationData = static_cast<NeslSimulationData *>(localDW->STATE_1_SimData);
  time = (*(dual_arm_description_elfin3_M->timingBridge->
            taskTime[dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0]]));
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &time;
  simulationData->mData->mContStates.mN = 24;
  simulationData->mData->mContStates.mX =
    &localX->dual_arm_description_elfin3l_el[0];
  simulationData->mData->mDiscStates.mN = 0;
  simulationData->mData->mDiscStates.mX = &localDW->STATE_1_Discrete;
  simulationData->mData->mModeVector.mN = 0;
  simulationData->mData->mModeVector.mX = &localDW->STATE_1_Modes;
  tmp = false;
  simulationData->mData->mFoundZcEvents = tmp;
  simulationData->mData->mIsMajorTimeStep = rtmIsMajorTimeStep
    (dual_arm_description_elfin3_M);
  tmp = false;
  simulationData->mData->mIsSolverAssertCheck = tmp;
  simulationData->mData->mIsSolverCheckingCIC = false;
  tmp = rtsiIsSolverComputingJacobian(dual_arm_description_elfin3_M->solverInfo);
  simulationData->mData->mIsComputingJacobian = tmp;
  simulationData->mData->mIsEvaluatingF0 = false;
  simulationData->mData->mIsSolverRequestingReset = false;
  simulationData->mData->mIsModeUpdateTimeStep = rtsiIsModeUpdateTimeStep
    (dual_arm_description_elfin3_M->solverInfo);
  tmp_1[0] = 0;
  tmp_0[0] = localB->INPUT_11_1_1[0];
  tmp_0[1] = localB->INPUT_11_1_1[1];
  tmp_0[2] = localB->INPUT_11_1_1[2];
  tmp_0[3] = localB->INPUT_11_1_1[3];
  tmp_1[1] = 4;
  tmp_0[4] = localB->INPUT_1_1_1[0];
  tmp_0[5] = localB->INPUT_1_1_1[1];
  tmp_0[6] = localB->INPUT_1_1_1[2];
  tmp_0[7] = localB->INPUT_1_1_1[3];
  tmp_1[2] = 8;
  tmp_0[8] = localB->INPUT_2_1_1[0];
  tmp_0[9] = localB->INPUT_2_1_1[1];
  tmp_0[10] = localB->INPUT_2_1_1[2];
  tmp_0[11] = localB->INPUT_2_1_1[3];
  tmp_1[3] = 12;
  tmp_0[12] = localB->INPUT_5_1_1[0];
  tmp_0[13] = localB->INPUT_5_1_1[1];
  tmp_0[14] = localB->INPUT_5_1_1[2];
  tmp_0[15] = localB->INPUT_5_1_1[3];
  tmp_1[4] = 16;
  tmp_0[16] = localB->INPUT_6_1_1[0];
  tmp_0[17] = localB->INPUT_6_1_1[1];
  tmp_0[18] = localB->INPUT_6_1_1[2];
  tmp_0[19] = localB->INPUT_6_1_1[3];
  tmp_1[5] = 20;
  tmp_0[20] = localB->INPUT_7_1_1[0];
  tmp_0[21] = localB->INPUT_7_1_1[1];
  tmp_0[22] = localB->INPUT_7_1_1[2];
  tmp_0[23] = localB->INPUT_7_1_1[3];
  tmp_1[6] = 24;
  tmp_0[24] = localB->INPUT_8_1_1[0];
  tmp_0[25] = localB->INPUT_8_1_1[1];
  tmp_0[26] = localB->INPUT_8_1_1[2];
  tmp_0[27] = localB->INPUT_8_1_1[3];
  tmp_1[7] = 28;
  tmp_0[28] = localB->INPUT_9_1_1[0];
  tmp_0[29] = localB->INPUT_9_1_1[1];
  tmp_0[30] = localB->INPUT_9_1_1[2];
  tmp_0[31] = localB->INPUT_9_1_1[3];
  tmp_1[8] = 32;
  tmp_0[32] = localB->INPUT_10_1_1[0];
  tmp_0[33] = localB->INPUT_10_1_1[1];
  tmp_0[34] = localB->INPUT_10_1_1[2];
  tmp_0[35] = localB->INPUT_10_1_1[3];
  tmp_1[9] = 36;
  tmp_0[36] = localB->INPUT_12_1_1[0];
  tmp_0[37] = localB->INPUT_12_1_1[1];
  tmp_0[38] = localB->INPUT_12_1_1[2];
  tmp_0[39] = localB->INPUT_12_1_1[3];
  tmp_1[10] = 40;
  tmp_0[40] = localB->INPUT_3_1_1[0];
  tmp_0[41] = localB->INPUT_3_1_1[1];
  tmp_0[42] = localB->INPUT_3_1_1[2];
  tmp_0[43] = localB->INPUT_3_1_1[3];
  tmp_1[11] = 44;
  tmp_0[44] = localB->INPUT_4_1_1[0];
  tmp_0[45] = localB->INPUT_4_1_1[1];
  tmp_0[46] = localB->INPUT_4_1_1[2];
  tmp_0[47] = localB->INPUT_4_1_1[3];
  tmp_1[12] = 48;
  simulationData->mData->mInputValues.mN = 48;
  simulationData->mData->mInputValues.mX = &tmp_0[0];
  simulationData->mData->mInputOffsets.mN = 13;
  simulationData->mData->mInputOffsets.mX = &tmp_1[0];
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr);
  diagnosticTree = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_2 = ne_simulator_method(static_cast<NeslSimulator *>
    (localDW->STATE_1_Simulator), NESL_SIM_UPDATE, simulationData,
    diagnosticManager);
  if (tmp_2 != 0) {
    tmp = error_buffer_is_empty(rtmGetErrorStatus(dual_arm_description_elfin3_M));
    if (tmp) {
      msg = rtw_diagnostics_msg(diagnosticTree);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg);
    }
  }

  // End of Update for SimscapeExecutionBlock: '<S99>/STATE_1'
}

// Derivatives for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_elfi_Deriv(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX, XDot_dual_arm_description_e_n_T *localXdot)
{
  NeslSimulationData *simulationData;
  NeuDiagnosticManager *diagnosticManager;
  NeuDiagnosticTree *diagnosticTree;
  char *msg;
  real_T tmp_0[48];
  real_T time;
  int32_T tmp_2;
  int_T tmp_1[13];
  boolean_T tmp;

  // Derivatives for SimscapeExecutionBlock: '<S99>/STATE_1'
  simulationData = static_cast<NeslSimulationData *>(localDW->STATE_1_SimData);
  time = (*(dual_arm_description_elfin3_M->timingBridge->
            taskTime[dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0]]));
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &time;
  simulationData->mData->mContStates.mN = 24;
  simulationData->mData->mContStates.mX =
    &localX->dual_arm_description_elfin3l_el[0];
  simulationData->mData->mDiscStates.mN = 0;
  simulationData->mData->mDiscStates.mX = &localDW->STATE_1_Discrete;
  simulationData->mData->mModeVector.mN = 0;
  simulationData->mData->mModeVector.mX = &localDW->STATE_1_Modes;
  tmp = false;
  simulationData->mData->mFoundZcEvents = tmp;
  simulationData->mData->mIsMajorTimeStep = rtmIsMajorTimeStep
    (dual_arm_description_elfin3_M);
  tmp = false;
  simulationData->mData->mIsSolverAssertCheck = tmp;
  simulationData->mData->mIsSolverCheckingCIC = false;
  tmp = rtsiIsSolverComputingJacobian(dual_arm_description_elfin3_M->solverInfo);
  simulationData->mData->mIsComputingJacobian = tmp;
  simulationData->mData->mIsEvaluatingF0 = false;
  simulationData->mData->mIsSolverRequestingReset = false;
  simulationData->mData->mIsModeUpdateTimeStep = rtsiIsModeUpdateTimeStep
    (dual_arm_description_elfin3_M->solverInfo);
  tmp_1[0] = 0;
  tmp_0[0] = localB->INPUT_11_1_1[0];
  tmp_0[1] = localB->INPUT_11_1_1[1];
  tmp_0[2] = localB->INPUT_11_1_1[2];
  tmp_0[3] = localB->INPUT_11_1_1[3];
  tmp_1[1] = 4;
  tmp_0[4] = localB->INPUT_1_1_1[0];
  tmp_0[5] = localB->INPUT_1_1_1[1];
  tmp_0[6] = localB->INPUT_1_1_1[2];
  tmp_0[7] = localB->INPUT_1_1_1[3];
  tmp_1[2] = 8;
  tmp_0[8] = localB->INPUT_2_1_1[0];
  tmp_0[9] = localB->INPUT_2_1_1[1];
  tmp_0[10] = localB->INPUT_2_1_1[2];
  tmp_0[11] = localB->INPUT_2_1_1[3];
  tmp_1[3] = 12;
  tmp_0[12] = localB->INPUT_5_1_1[0];
  tmp_0[13] = localB->INPUT_5_1_1[1];
  tmp_0[14] = localB->INPUT_5_1_1[2];
  tmp_0[15] = localB->INPUT_5_1_1[3];
  tmp_1[4] = 16;
  tmp_0[16] = localB->INPUT_6_1_1[0];
  tmp_0[17] = localB->INPUT_6_1_1[1];
  tmp_0[18] = localB->INPUT_6_1_1[2];
  tmp_0[19] = localB->INPUT_6_1_1[3];
  tmp_1[5] = 20;
  tmp_0[20] = localB->INPUT_7_1_1[0];
  tmp_0[21] = localB->INPUT_7_1_1[1];
  tmp_0[22] = localB->INPUT_7_1_1[2];
  tmp_0[23] = localB->INPUT_7_1_1[3];
  tmp_1[6] = 24;
  tmp_0[24] = localB->INPUT_8_1_1[0];
  tmp_0[25] = localB->INPUT_8_1_1[1];
  tmp_0[26] = localB->INPUT_8_1_1[2];
  tmp_0[27] = localB->INPUT_8_1_1[3];
  tmp_1[7] = 28;
  tmp_0[28] = localB->INPUT_9_1_1[0];
  tmp_0[29] = localB->INPUT_9_1_1[1];
  tmp_0[30] = localB->INPUT_9_1_1[2];
  tmp_0[31] = localB->INPUT_9_1_1[3];
  tmp_1[8] = 32;
  tmp_0[32] = localB->INPUT_10_1_1[0];
  tmp_0[33] = localB->INPUT_10_1_1[1];
  tmp_0[34] = localB->INPUT_10_1_1[2];
  tmp_0[35] = localB->INPUT_10_1_1[3];
  tmp_1[9] = 36;
  tmp_0[36] = localB->INPUT_12_1_1[0];
  tmp_0[37] = localB->INPUT_12_1_1[1];
  tmp_0[38] = localB->INPUT_12_1_1[2];
  tmp_0[39] = localB->INPUT_12_1_1[3];
  tmp_1[10] = 40;
  tmp_0[40] = localB->INPUT_3_1_1[0];
  tmp_0[41] = localB->INPUT_3_1_1[1];
  tmp_0[42] = localB->INPUT_3_1_1[2];
  tmp_0[43] = localB->INPUT_3_1_1[3];
  tmp_1[11] = 44;
  tmp_0[44] = localB->INPUT_4_1_1[0];
  tmp_0[45] = localB->INPUT_4_1_1[1];
  tmp_0[46] = localB->INPUT_4_1_1[2];
  tmp_0[47] = localB->INPUT_4_1_1[3];
  tmp_1[12] = 48;
  simulationData->mData->mInputValues.mN = 48;
  simulationData->mData->mInputValues.mX = &tmp_0[0];
  simulationData->mData->mInputOffsets.mN = 13;
  simulationData->mData->mInputOffsets.mX = &tmp_1[0];
  simulationData->mData->mDx.mN = 24;
  simulationData->mData->mDx.mX = &localXdot->dual_arm_description_elfin3l_el[0];
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr);
  diagnosticTree = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_2 = ne_simulator_method(static_cast<NeslSimulator *>
    (localDW->STATE_1_Simulator), NESL_SIM_DERIVATIVES, simulationData,
    diagnosticManager);
  if (tmp_2 != 0) {
    tmp = error_buffer_is_empty(rtmGetErrorStatus(dual_arm_description_elfin3_M));
    if (tmp) {
      msg = rtw_diagnostics_msg(diagnosticTree);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg);
    }
  }

  // End of Derivatives for SimscapeExecutionBlock: '<S99>/STATE_1'
}

// Projection for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_Projection(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX)
{
  NeslSimulationData *simulationData;
  NeuDiagnosticManager *diagnosticManager;
  NeuDiagnosticTree *diagnosticTree;
  char *msg;
  real_T tmp_0[48];
  real_T time;
  int32_T tmp_2;
  int_T tmp_1[13];
  boolean_T tmp;

  // Projection for SimscapeExecutionBlock: '<S99>/STATE_1'
  simulationData = static_cast<NeslSimulationData *>(localDW->STATE_1_SimData);
  time = (*(dual_arm_description_elfin3_M->timingBridge->
            taskTime[dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0]]));
  simulationData->mData->mTime.mN = 1;
  simulationData->mData->mTime.mX = &time;
  simulationData->mData->mContStates.mN = 24;
  simulationData->mData->mContStates.mX =
    &localX->dual_arm_description_elfin3l_el[0];
  simulationData->mData->mDiscStates.mN = 0;
  simulationData->mData->mDiscStates.mX = &localDW->STATE_1_Discrete;
  simulationData->mData->mModeVector.mN = 0;
  simulationData->mData->mModeVector.mX = &localDW->STATE_1_Modes;
  tmp = false;
  simulationData->mData->mFoundZcEvents = tmp;
  simulationData->mData->mIsMajorTimeStep = rtmIsMajorTimeStep
    (dual_arm_description_elfin3_M);
  tmp = false;
  simulationData->mData->mIsSolverAssertCheck = tmp;
  simulationData->mData->mIsSolverCheckingCIC = false;
  tmp = rtsiIsSolverComputingJacobian(dual_arm_description_elfin3_M->solverInfo);
  simulationData->mData->mIsComputingJacobian = tmp;
  simulationData->mData->mIsEvaluatingF0 = false;
  simulationData->mData->mIsSolverRequestingReset = false;
  simulationData->mData->mIsModeUpdateTimeStep = rtsiIsModeUpdateTimeStep
    (dual_arm_description_elfin3_M->solverInfo);
  tmp_1[0] = 0;
  tmp_0[0] = localB->INPUT_11_1_1[0];
  tmp_0[1] = localB->INPUT_11_1_1[1];
  tmp_0[2] = localB->INPUT_11_1_1[2];
  tmp_0[3] = localB->INPUT_11_1_1[3];
  tmp_1[1] = 4;
  tmp_0[4] = localB->INPUT_1_1_1[0];
  tmp_0[5] = localB->INPUT_1_1_1[1];
  tmp_0[6] = localB->INPUT_1_1_1[2];
  tmp_0[7] = localB->INPUT_1_1_1[3];
  tmp_1[2] = 8;
  tmp_0[8] = localB->INPUT_2_1_1[0];
  tmp_0[9] = localB->INPUT_2_1_1[1];
  tmp_0[10] = localB->INPUT_2_1_1[2];
  tmp_0[11] = localB->INPUT_2_1_1[3];
  tmp_1[3] = 12;
  tmp_0[12] = localB->INPUT_5_1_1[0];
  tmp_0[13] = localB->INPUT_5_1_1[1];
  tmp_0[14] = localB->INPUT_5_1_1[2];
  tmp_0[15] = localB->INPUT_5_1_1[3];
  tmp_1[4] = 16;
  tmp_0[16] = localB->INPUT_6_1_1[0];
  tmp_0[17] = localB->INPUT_6_1_1[1];
  tmp_0[18] = localB->INPUT_6_1_1[2];
  tmp_0[19] = localB->INPUT_6_1_1[3];
  tmp_1[5] = 20;
  tmp_0[20] = localB->INPUT_7_1_1[0];
  tmp_0[21] = localB->INPUT_7_1_1[1];
  tmp_0[22] = localB->INPUT_7_1_1[2];
  tmp_0[23] = localB->INPUT_7_1_1[3];
  tmp_1[6] = 24;
  tmp_0[24] = localB->INPUT_8_1_1[0];
  tmp_0[25] = localB->INPUT_8_1_1[1];
  tmp_0[26] = localB->INPUT_8_1_1[2];
  tmp_0[27] = localB->INPUT_8_1_1[3];
  tmp_1[7] = 28;
  tmp_0[28] = localB->INPUT_9_1_1[0];
  tmp_0[29] = localB->INPUT_9_1_1[1];
  tmp_0[30] = localB->INPUT_9_1_1[2];
  tmp_0[31] = localB->INPUT_9_1_1[3];
  tmp_1[8] = 32;
  tmp_0[32] = localB->INPUT_10_1_1[0];
  tmp_0[33] = localB->INPUT_10_1_1[1];
  tmp_0[34] = localB->INPUT_10_1_1[2];
  tmp_0[35] = localB->INPUT_10_1_1[3];
  tmp_1[9] = 36;
  tmp_0[36] = localB->INPUT_12_1_1[0];
  tmp_0[37] = localB->INPUT_12_1_1[1];
  tmp_0[38] = localB->INPUT_12_1_1[2];
  tmp_0[39] = localB->INPUT_12_1_1[3];
  tmp_1[10] = 40;
  tmp_0[40] = localB->INPUT_3_1_1[0];
  tmp_0[41] = localB->INPUT_3_1_1[1];
  tmp_0[42] = localB->INPUT_3_1_1[2];
  tmp_0[43] = localB->INPUT_3_1_1[3];
  tmp_1[11] = 44;
  tmp_0[44] = localB->INPUT_4_1_1[0];
  tmp_0[45] = localB->INPUT_4_1_1[1];
  tmp_0[46] = localB->INPUT_4_1_1[2];
  tmp_0[47] = localB->INPUT_4_1_1[3];
  tmp_1[12] = 48;
  simulationData->mData->mInputValues.mN = 48;
  simulationData->mData->mInputValues.mX = &tmp_0[0];
  simulationData->mData->mInputOffsets.mN = 13;
  simulationData->mData->mInputOffsets.mX = &tmp_1[0];
  diagnosticManager = static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr);
  diagnosticTree = neu_diagnostic_manager_get_initial_tree(diagnosticManager);
  tmp_2 = ne_simulator_method(static_cast<NeslSimulator *>
    (localDW->STATE_1_Simulator), NESL_SIM_PROJECTION, simulationData,
    diagnosticManager);
  if (tmp_2 != 0) {
    tmp = error_buffer_is_empty(rtmGetErrorStatus(dual_arm_description_elfin3_M));
    if (tmp) {
      msg = rtw_diagnostics_msg(diagnosticTree);
      rtmSetErrorStatus(dual_arm_description_elfin3_M, msg);
    }
  }

  // End of Projection for SimscapeExecutionBlock: '<S99>/STATE_1'
}

// Termination for referenced model: 'dual_arm_description_elfin3'
void dual_arm_description_elfin_Term(DW_dual_arm_description_elf_f_T *localDW)
{
  // Terminate for SimscapeExecutionBlock: '<S99>/STATE_1'
  neu_destroy_diagnostic_manager(static_cast<NeuDiagnosticManager *>
    (localDW->STATE_1_DiagMgr));
  nesl_destroy_simulation_data(static_cast<NeslSimulationData *>
    (localDW->STATE_1_SimData));
  nesl_erase_simulator("dual_arm_description_elfin3/Solver Configuration_1");
  nesl_destroy_registry();

  // Terminate for SimscapeExecutionBlock: '<S99>/OUTPUT_1_0'
  neu_destroy_diagnostic_manager(static_cast<NeuDiagnosticManager *>
    (localDW->OUTPUT_1_0_DiagMgr));
  nesl_destroy_simulation_data(static_cast<NeslSimulationData *>
    (localDW->OUTPUT_1_0_SimData));
  nesl_erase_simulator("dual_arm_description_elfin3/Solver Configuration_1");
  nesl_destroy_registry();
}

// Model initialize function
void dual_arm_description_initialize(const char_T **rt_errorStatus, boolean_T
  *rt_stopRequested, RTWSolverInfo *rt_solverInfo, const rtTimingBridge
  *timingBridge, int_T mdlref_TID0, int_T mdlref_TID1,
  RT_MODEL_dual_arm_description_T *const dual_arm_description_elfin3_M)
{
  // Registration code

  // setup the global timing engine
  dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[0] = mdlref_TID0;
  dual_arm_description_elfin3_M->Timing.mdlref_GlobalTID[1] = mdlref_TID1;
  dual_arm_description_elfin3_M->timingBridge = (timingBridge);

  // initialize error status
  rtmSetErrorStatusPointer(dual_arm_description_elfin3_M, rt_errorStatus);

  // initialize stop requested flag
  rtmSetStopRequestedPtr(dual_arm_description_elfin3_M, rt_stopRequested);

  // initialize RTWSolverInfo
  dual_arm_description_elfin3_M->solverInfo = (rt_solverInfo);

  // Set the Timing fields to the appropriate data in the RTWSolverInfo
  rtmSetSimTimeStepPointer(dual_arm_description_elfin3_M, rtsiGetSimTimeStepPtr
    (dual_arm_description_elfin3_M->solverInfo));
  dual_arm_description_elfin3_M->Timing.stepSize0 = (rtsiGetStepSize
    (dual_arm_description_elfin3_M->solverInfo));
}

//
// File trailer for generated code.
//
// [EOF]
//
