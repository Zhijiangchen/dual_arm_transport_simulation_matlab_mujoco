//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: dual_arm_description_elfin3.h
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
#ifndef RTW_HEADER_dual_arm_description_elfin3_h_
#define RTW_HEADER_dual_arm_description_elfin3_h_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "nesl_rtw.h"
#include "dual_arm_description_elfin3_ac3677bf_1_gateway.h"
#include "dual_arm_description_elfin3_types.h"
#include "model_reference_types.h"

// Block signals for model 'dual_arm_description_elfin3'
struct B_dual_arm_description_elfi_c_T {
  real_T STATE_1[24];                  // '<S99>/STATE_1'
  real_T INPUT_11_1_1[4];              // '<S99>/INPUT_11_1_1'
  real_T INPUT_1_1_1[4];               // '<S99>/INPUT_1_1_1'
  real_T INPUT_2_1_1[4];               // '<S99>/INPUT_2_1_1'
  real_T INPUT_5_1_1[4];               // '<S99>/INPUT_5_1_1'
  real_T INPUT_6_1_1[4];               // '<S99>/INPUT_6_1_1'
  real_T INPUT_7_1_1[4];               // '<S99>/INPUT_7_1_1'
  real_T INPUT_8_1_1[4];               // '<S99>/INPUT_8_1_1'
  real_T INPUT_9_1_1[4];               // '<S99>/INPUT_9_1_1'
  real_T INPUT_10_1_1[4];              // '<S99>/INPUT_10_1_1'
  real_T INPUT_12_1_1[4];              // '<S99>/INPUT_12_1_1'
  real_T INPUT_3_1_1[4];               // '<S99>/INPUT_3_1_1'
  real_T INPUT_4_1_1[4];               // '<S99>/INPUT_4_1_1'
};

// Block states (default storage) for model 'dual_arm_description_elfin3'
struct DW_dual_arm_description_elf_f_T {
  real_T INPUT_11_1_1_Discrete[2];     // '<S99>/INPUT_11_1_1'
  real_T INPUT_1_1_1_Discrete[2];      // '<S99>/INPUT_1_1_1'
  real_T INPUT_2_1_1_Discrete[2];      // '<S99>/INPUT_2_1_1'
  real_T INPUT_5_1_1_Discrete[2];      // '<S99>/INPUT_5_1_1'
  real_T INPUT_6_1_1_Discrete[2];      // '<S99>/INPUT_6_1_1'
  real_T INPUT_7_1_1_Discrete[2];      // '<S99>/INPUT_7_1_1'
  real_T INPUT_8_1_1_Discrete[2];      // '<S99>/INPUT_8_1_1'
  real_T INPUT_9_1_1_Discrete[2];      // '<S99>/INPUT_9_1_1'
  real_T INPUT_10_1_1_Discrete[2];     // '<S99>/INPUT_10_1_1'
  real_T INPUT_12_1_1_Discrete[2];     // '<S99>/INPUT_12_1_1'
  real_T INPUT_3_1_1_Discrete[2];      // '<S99>/INPUT_3_1_1'
  real_T INPUT_4_1_1_Discrete[2];      // '<S99>/INPUT_4_1_1'
  real_T STATE_1_Discrete;             // '<S99>/STATE_1'
  real_T OUTPUT_1_0_Discrete;          // '<S99>/OUTPUT_1_0'
  void* STATE_1_Simulator;             // '<S99>/STATE_1'
  void* STATE_1_SimData;               // '<S99>/STATE_1'
  void* STATE_1_DiagMgr;               // '<S99>/STATE_1'
  void* STATE_1_ZcLogger;              // '<S99>/STATE_1'
  void* STATE_1_TsInfo;                // '<S99>/STATE_1'
  void* SINK_1_RtwLogger;              // '<S99>/SINK_1'
  void* SINK_1_RtwLogBuffer;           // '<S99>/SINK_1'
  void* SINK_1_RtwLogFcnManager;       // '<S99>/SINK_1'
  void* OUTPUT_1_0_Simulator;          // '<S99>/OUTPUT_1_0'
  void* OUTPUT_1_0_SimData;            // '<S99>/OUTPUT_1_0'
  void* OUTPUT_1_0_DiagMgr;            // '<S99>/OUTPUT_1_0'
  void* OUTPUT_1_0_ZcLogger;           // '<S99>/OUTPUT_1_0'
  void* OUTPUT_1_0_TsInfo;             // '<S99>/OUTPUT_1_0'
  int_T STATE_1_Modes;                 // '<S99>/STATE_1'
  int_T OUTPUT_1_0_Modes;              // '<S99>/OUTPUT_1_0'
  boolean_T STATE_1_FirstOutput;       // '<S99>/STATE_1'
  boolean_T OUTPUT_1_0_FirstOutput;    // '<S99>/OUTPUT_1_0'
};

// Continuous states for model 'dual_arm_description_elfin3'
struct X_dual_arm_description_elfi_n_T {
  real_T dual_arm_description_elfin3l_el[24];// '<S99>/STATE_1'
};

// State derivatives for model 'dual_arm_description_elfin3'
struct XDot_dual_arm_description_e_n_T {
  real_T dual_arm_description_elfin3l_el[24];// '<S99>/STATE_1'
};

// State Disabled for model 'dual_arm_description_elfin3'
struct XDis_dual_arm_description_e_n_T {
  boolean_T dual_arm_description_elfin3l_el[24];// '<S99>/STATE_1'
};

// Real-time Model Data Structure
struct tag_RTM_dual_arm_description__T {
  const char_T **errorStatus;
  RTWSolverInfo *solverInfo;
  const rtTimingBridge *timingBridge;

  //
  //  Timing:
  //  The following substructure contains information regarding
  //  the timing information for the model.

  struct {
    time_T stepSize0;
    int_T mdlref_GlobalTID[2];
    SimTimeStep *simTimeStep;
    boolean_T *stopRequestedFlag;
  } Timing;
};

struct MdlrefDW_dual_arm_description_T {
  B_dual_arm_description_elfi_c_T rtb;
  DW_dual_arm_description_elf_f_T rtdw;
  RT_MODEL_dual_arm_description_T rtm;
};

// Model reference registration function
extern void dual_arm_description_initialize(const char_T **rt_errorStatus,
  boolean_T *rt_stopRequested, RTWSolverInfo *rt_solverInfo, const
  rtTimingBridge *timingBridge, int_T mdlref_TID0, int_T mdlref_TID1,
  RT_MODEL_dual_arm_description_T *const dual_arm_description_elfin3_M);
extern void dual_arm_description_elfin_Init(RT_MODEL_dual_arm_description_T *
  const dual_arm_description_elfin3_M, DW_dual_arm_description_elf_f_T *localDW);
extern void dual_arm_description_elfi_Deriv(RT_MODEL_dual_arm_description_T *
  const dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX, XDot_dual_arm_description_e_n_T *localXdot);
extern void dual_arm_description_Projection(RT_MODEL_dual_arm_description_T *
  const dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX);
extern void dual_arm_description_elf_Update(RT_MODEL_dual_arm_description_T *
  const dual_arm_description_elfin3_M, B_dual_arm_description_elfi_c_T *localB,
  DW_dual_arm_description_elf_f_T *localDW, X_dual_arm_description_elfi_n_T
  *localX);
extern void dual_arm_description_elfin3(RT_MODEL_dual_arm_description_T * const
  dual_arm_description_elfin3_M, const real_T rtu_tau_Inport[12], real_T
  rty_qOutport[12], real_T rty_dqOutport[12], B_dual_arm_description_elfi_c_T
  *localB, DW_dual_arm_description_elf_f_T *localDW,
  X_dual_arm_description_elfi_n_T *localX);
extern void dual_arm_description_elfin_Term(DW_dual_arm_description_elf_f_T
  *localDW);

//-
//  The generated code includes comments that allow you to trace directly
//  back to the appropriate location in the model.  The basic format
//  is <system>/block_name, where system is the system number (uniquely
//  assigned by Simulink) and block_name is the name of the block.
//
//  Use the MATLAB hilite_system command to trace the generated code back
//  to the model.  For example,
//
//  hilite_system('<S3>')    - opens system 3
//  hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
//
//  Here is the system hierarchy for this model
//
//  '<Root>' : 'dual_arm_description_elfin3'
//  '<S1>'   : 'dual_arm_description_elfin3/PS-Simulink Converter'
//  '<S2>'   : 'dual_arm_description_elfin3/PS-Simulink Converter1'
//  '<S3>'   : 'dual_arm_description_elfin3/PS-Simulink Converter10'
//  '<S4>'   : 'dual_arm_description_elfin3/PS-Simulink Converter11'
//  '<S5>'   : 'dual_arm_description_elfin3/PS-Simulink Converter12'
//  '<S6>'   : 'dual_arm_description_elfin3/PS-Simulink Converter13'
//  '<S7>'   : 'dual_arm_description_elfin3/PS-Simulink Converter14'
//  '<S8>'   : 'dual_arm_description_elfin3/PS-Simulink Converter15'
//  '<S9>'   : 'dual_arm_description_elfin3/PS-Simulink Converter16'
//  '<S10>'  : 'dual_arm_description_elfin3/PS-Simulink Converter17'
//  '<S11>'  : 'dual_arm_description_elfin3/PS-Simulink Converter18'
//  '<S12>'  : 'dual_arm_description_elfin3/PS-Simulink Converter19'
//  '<S13>'  : 'dual_arm_description_elfin3/PS-Simulink Converter2'
//  '<S14>'  : 'dual_arm_description_elfin3/PS-Simulink Converter20'
//  '<S15>'  : 'dual_arm_description_elfin3/PS-Simulink Converter21'
//  '<S16>'  : 'dual_arm_description_elfin3/PS-Simulink Converter22'
//  '<S17>'  : 'dual_arm_description_elfin3/PS-Simulink Converter23'
//  '<S18>'  : 'dual_arm_description_elfin3/PS-Simulink Converter3'
//  '<S19>'  : 'dual_arm_description_elfin3/PS-Simulink Converter4'
//  '<S20>'  : 'dual_arm_description_elfin3/PS-Simulink Converter5'
//  '<S21>'  : 'dual_arm_description_elfin3/PS-Simulink Converter6'
//  '<S22>'  : 'dual_arm_description_elfin3/PS-Simulink Converter7'
//  '<S23>'  : 'dual_arm_description_elfin3/PS-Simulink Converter8'
//  '<S24>'  : 'dual_arm_description_elfin3/PS-Simulink Converter9'
//  '<S25>'  : 'dual_arm_description_elfin3/Simulink-PS Converter'
//  '<S26>'  : 'dual_arm_description_elfin3/Simulink-PS Converter1'
//  '<S27>'  : 'dual_arm_description_elfin3/Simulink-PS Converter10'
//  '<S28>'  : 'dual_arm_description_elfin3/Simulink-PS Converter11'
//  '<S29>'  : 'dual_arm_description_elfin3/Simulink-PS Converter2'
//  '<S30>'  : 'dual_arm_description_elfin3/Simulink-PS Converter3'
//  '<S31>'  : 'dual_arm_description_elfin3/Simulink-PS Converter4'
//  '<S32>'  : 'dual_arm_description_elfin3/Simulink-PS Converter5'
//  '<S33>'  : 'dual_arm_description_elfin3/Simulink-PS Converter6'
//  '<S34>'  : 'dual_arm_description_elfin3/Simulink-PS Converter7'
//  '<S35>'  : 'dual_arm_description_elfin3/Simulink-PS Converter8'
//  '<S36>'  : 'dual_arm_description_elfin3/Simulink-PS Converter9'
//  '<S37>'  : 'dual_arm_description_elfin3/Solver Configuration'
//  '<S38>'  : 'dual_arm_description_elfin3/gripper_body_l'
//  '<S39>'  : 'dual_arm_description_elfin3/gripper_body_r'
//  '<S40>'  : 'dual_arm_description_elfin3/gripper_tcp_l'
//  '<S41>'  : 'dual_arm_description_elfin3/gripper_tcp_r'
//  '<S42>'  : 'dual_arm_description_elfin3/l_elfin_base'
//  '<S43>'  : 'dual_arm_description_elfin3/l_elfin_base_link'
//  '<S44>'  : 'dual_arm_description_elfin3/l_elfin_end_link'
//  '<S45>'  : 'dual_arm_description_elfin3/l_elfin_link1'
//  '<S46>'  : 'dual_arm_description_elfin3/l_elfin_link2'
//  '<S47>'  : 'dual_arm_description_elfin3/l_elfin_link3'
//  '<S48>'  : 'dual_arm_description_elfin3/l_elfin_link4'
//  '<S49>'  : 'dual_arm_description_elfin3/l_elfin_link5'
//  '<S50>'  : 'dual_arm_description_elfin3/l_elfin_link6'
//  '<S51>'  : 'dual_arm_description_elfin3/l_ft_body'
//  '<S52>'  : 'dual_arm_description_elfin3/r_elfin_base'
//  '<S53>'  : 'dual_arm_description_elfin3/r_elfin_base_link'
//  '<S54>'  : 'dual_arm_description_elfin3/r_elfin_end_link'
//  '<S55>'  : 'dual_arm_description_elfin3/r_elfin_link1'
//  '<S56>'  : 'dual_arm_description_elfin3/r_elfin_link2'
//  '<S57>'  : 'dual_arm_description_elfin3/r_elfin_link3'
//  '<S58>'  : 'dual_arm_description_elfin3/r_elfin_link4'
//  '<S59>'  : 'dual_arm_description_elfin3/r_elfin_link5'
//  '<S60>'  : 'dual_arm_description_elfin3/r_elfin_link6'
//  '<S61>'  : 'dual_arm_description_elfin3/r_ft_body'
//  '<S62>'  : 'dual_arm_description_elfin3/world'
//  '<S63>'  : 'dual_arm_description_elfin3/PS-Simulink Converter/EVAL_KEY'
//  '<S64>'  : 'dual_arm_description_elfin3/PS-Simulink Converter1/EVAL_KEY'
//  '<S65>'  : 'dual_arm_description_elfin3/PS-Simulink Converter10/EVAL_KEY'
//  '<S66>'  : 'dual_arm_description_elfin3/PS-Simulink Converter11/EVAL_KEY'
//  '<S67>'  : 'dual_arm_description_elfin3/PS-Simulink Converter12/EVAL_KEY'
//  '<S68>'  : 'dual_arm_description_elfin3/PS-Simulink Converter13/EVAL_KEY'
//  '<S69>'  : 'dual_arm_description_elfin3/PS-Simulink Converter14/EVAL_KEY'
//  '<S70>'  : 'dual_arm_description_elfin3/PS-Simulink Converter15/EVAL_KEY'
//  '<S71>'  : 'dual_arm_description_elfin3/PS-Simulink Converter16/EVAL_KEY'
//  '<S72>'  : 'dual_arm_description_elfin3/PS-Simulink Converter17/EVAL_KEY'
//  '<S73>'  : 'dual_arm_description_elfin3/PS-Simulink Converter18/EVAL_KEY'
//  '<S74>'  : 'dual_arm_description_elfin3/PS-Simulink Converter19/EVAL_KEY'
//  '<S75>'  : 'dual_arm_description_elfin3/PS-Simulink Converter2/EVAL_KEY'
//  '<S76>'  : 'dual_arm_description_elfin3/PS-Simulink Converter20/EVAL_KEY'
//  '<S77>'  : 'dual_arm_description_elfin3/PS-Simulink Converter21/EVAL_KEY'
//  '<S78>'  : 'dual_arm_description_elfin3/PS-Simulink Converter22/EVAL_KEY'
//  '<S79>'  : 'dual_arm_description_elfin3/PS-Simulink Converter23/EVAL_KEY'
//  '<S80>'  : 'dual_arm_description_elfin3/PS-Simulink Converter3/EVAL_KEY'
//  '<S81>'  : 'dual_arm_description_elfin3/PS-Simulink Converter4/EVAL_KEY'
//  '<S82>'  : 'dual_arm_description_elfin3/PS-Simulink Converter5/EVAL_KEY'
//  '<S83>'  : 'dual_arm_description_elfin3/PS-Simulink Converter6/EVAL_KEY'
//  '<S84>'  : 'dual_arm_description_elfin3/PS-Simulink Converter7/EVAL_KEY'
//  '<S85>'  : 'dual_arm_description_elfin3/PS-Simulink Converter8/EVAL_KEY'
//  '<S86>'  : 'dual_arm_description_elfin3/PS-Simulink Converter9/EVAL_KEY'
//  '<S87>'  : 'dual_arm_description_elfin3/Simulink-PS Converter/EVAL_KEY'
//  '<S88>'  : 'dual_arm_description_elfin3/Simulink-PS Converter1/EVAL_KEY'
//  '<S89>'  : 'dual_arm_description_elfin3/Simulink-PS Converter10/EVAL_KEY'
//  '<S90>'  : 'dual_arm_description_elfin3/Simulink-PS Converter11/EVAL_KEY'
//  '<S91>'  : 'dual_arm_description_elfin3/Simulink-PS Converter2/EVAL_KEY'
//  '<S92>'  : 'dual_arm_description_elfin3/Simulink-PS Converter3/EVAL_KEY'
//  '<S93>'  : 'dual_arm_description_elfin3/Simulink-PS Converter4/EVAL_KEY'
//  '<S94>'  : 'dual_arm_description_elfin3/Simulink-PS Converter5/EVAL_KEY'
//  '<S95>'  : 'dual_arm_description_elfin3/Simulink-PS Converter6/EVAL_KEY'
//  '<S96>'  : 'dual_arm_description_elfin3/Simulink-PS Converter7/EVAL_KEY'
//  '<S97>'  : 'dual_arm_description_elfin3/Simulink-PS Converter8/EVAL_KEY'
//  '<S98>'  : 'dual_arm_description_elfin3/Simulink-PS Converter9/EVAL_KEY'
//  '<S99>'  : 'dual_arm_description_elfin3/Solver Configuration/EVAL_KEY'

#endif                             // RTW_HEADER_dual_arm_description_elfin3_h_

//
// File trailer for generated code.
//
// [EOF]
//
