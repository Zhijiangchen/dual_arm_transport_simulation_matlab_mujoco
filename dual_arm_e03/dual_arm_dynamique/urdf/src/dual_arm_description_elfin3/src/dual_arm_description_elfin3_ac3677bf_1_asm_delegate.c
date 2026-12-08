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
#include "sm_CTarget.h"

void dual_arm_description_elfin3_ac3677bf_1_setTargets(const
  RuntimeDerivedValuesBundle *rtdv, CTarget *targets)
{
  (void) rtdv;
  (void) targets;
}

void dual_arm_description_elfin3_ac3677bf_1_resetAsmStateVector(const void *mech,
  double *state)
{
  double xx[1];
  (void) mech;
  xx[0] = 0.0;
  state[0] = xx[0];
  state[1] = xx[0];
  state[2] = xx[0];
  state[3] = xx[0];
  state[4] = xx[0];
  state[5] = xx[0];
  state[6] = xx[0];
  state[7] = xx[0];
  state[8] = xx[0];
  state[9] = xx[0];
  state[10] = xx[0];
  state[11] = xx[0];
  state[12] = xx[0];
  state[13] = xx[0];
  state[14] = xx[0];
  state[15] = xx[0];
  state[16] = xx[0];
  state[17] = xx[0];
  state[18] = xx[0];
  state[19] = xx[0];
  state[20] = xx[0];
  state[21] = xx[0];
  state[22] = xx[0];
  state[23] = xx[0];
}

void dual_arm_description_elfin3_ac3677bf_1_initializeTrackedAngleState(const
  void *mech, const RuntimeDerivedValuesBundle *rtdv, const int *modeVector,
  const double *motionData, double *state)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  (void) mech;
  (void) rtdvd;
  (void) rtdvi;
  (void) state;
  (void) modeVector;
  (void) motionData;
}

void dual_arm_description_elfin3_ac3677bf_1_computeDiscreteState(const void
  *mech, const RuntimeDerivedValuesBundle *rtdv, double *state)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  (void) mech;
  (void) rtdvd;
  (void) rtdvi;
  (void) state;
}

void dual_arm_description_elfin3_ac3677bf_1_adjustPosition(const void *mech,
  const double *dofDeltas, double *state)
{
  (void) mech;
  state[0] = state[0] + dofDeltas[0];
  state[2] = state[2] + dofDeltas[1];
  state[4] = state[4] + dofDeltas[2];
  state[6] = state[6] + dofDeltas[3];
  state[8] = state[8] + dofDeltas[4];
  state[10] = state[10] + dofDeltas[5];
  state[12] = state[12] + dofDeltas[6];
  state[14] = state[14] + dofDeltas[7];
  state[16] = state[16] + dofDeltas[8];
  state[18] = state[18] + dofDeltas[9];
  state[20] = state[20] + dofDeltas[10];
  state[22] = state[22] + dofDeltas[11];
}

static void perturbAsmJointPrimitiveState_2_0(double mag, double *state)
{
  state[0] = state[0] + mag;
}

static void perturbAsmJointPrimitiveState_2_0v(double mag, double *state)
{
  state[0] = state[0] + mag;
  state[1] = state[1] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_3_0(double mag, double *state)
{
  state[2] = state[2] + mag;
}

static void perturbAsmJointPrimitiveState_3_0v(double mag, double *state)
{
  state[2] = state[2] + mag;
  state[3] = state[3] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_4_0(double mag, double *state)
{
  state[4] = state[4] + mag;
}

static void perturbAsmJointPrimitiveState_4_0v(double mag, double *state)
{
  state[4] = state[4] + mag;
  state[5] = state[5] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_5_0(double mag, double *state)
{
  state[6] = state[6] + mag;
}

static void perturbAsmJointPrimitiveState_5_0v(double mag, double *state)
{
  state[6] = state[6] + mag;
  state[7] = state[7] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_6_0(double mag, double *state)
{
  state[8] = state[8] + mag;
}

static void perturbAsmJointPrimitiveState_6_0v(double mag, double *state)
{
  state[8] = state[8] + mag;
  state[9] = state[9] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_7_0(double mag, double *state)
{
  state[10] = state[10] + mag;
}

static void perturbAsmJointPrimitiveState_7_0v(double mag, double *state)
{
  state[10] = state[10] + mag;
  state[11] = state[11] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_14_0(double mag, double *state)
{
  state[12] = state[12] + mag;
}

static void perturbAsmJointPrimitiveState_14_0v(double mag, double *state)
{
  state[12] = state[12] + mag;
  state[13] = state[13] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_15_0(double mag, double *state)
{
  state[14] = state[14] + mag;
}

static void perturbAsmJointPrimitiveState_15_0v(double mag, double *state)
{
  state[14] = state[14] + mag;
  state[15] = state[15] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_16_0(double mag, double *state)
{
  state[16] = state[16] + mag;
}

static void perturbAsmJointPrimitiveState_16_0v(double mag, double *state)
{
  state[16] = state[16] + mag;
  state[17] = state[17] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_17_0(double mag, double *state)
{
  state[18] = state[18] + mag;
}

static void perturbAsmJointPrimitiveState_17_0v(double mag, double *state)
{
  state[18] = state[18] + mag;
  state[19] = state[19] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_18_0(double mag, double *state)
{
  state[20] = state[20] + mag;
}

static void perturbAsmJointPrimitiveState_18_0v(double mag, double *state)
{
  state[20] = state[20] + mag;
  state[21] = state[21] - 0.875 * mag;
}

static void perturbAsmJointPrimitiveState_19_0(double mag, double *state)
{
  state[22] = state[22] + mag;
}

static void perturbAsmJointPrimitiveState_19_0v(double mag, double *state)
{
  state[22] = state[22] + mag;
  state[23] = state[23] - 0.875 * mag;
}

void dual_arm_description_elfin3_ac3677bf_1_perturbAsmJointPrimitiveState(const
  void *mech, size_t stageIdx, size_t primIdx, double mag, boolean_T
  doPerturbVelocity, double *state)
{
  (void) mech;
  (void) stageIdx;
  (void) primIdx;
  (void) mag;
  (void) doPerturbVelocity;
  (void) state;
  switch ((stageIdx * 6 + primIdx) * 2 + (doPerturbVelocity ? 1 : 0))
  {
   case 24:
    perturbAsmJointPrimitiveState_2_0(mag, state);
    break;

   case 25:
    perturbAsmJointPrimitiveState_2_0v(mag, state);
    break;

   case 36:
    perturbAsmJointPrimitiveState_3_0(mag, state);
    break;

   case 37:
    perturbAsmJointPrimitiveState_3_0v(mag, state);
    break;

   case 48:
    perturbAsmJointPrimitiveState_4_0(mag, state);
    break;

   case 49:
    perturbAsmJointPrimitiveState_4_0v(mag, state);
    break;

   case 60:
    perturbAsmJointPrimitiveState_5_0(mag, state);
    break;

   case 61:
    perturbAsmJointPrimitiveState_5_0v(mag, state);
    break;

   case 72:
    perturbAsmJointPrimitiveState_6_0(mag, state);
    break;

   case 73:
    perturbAsmJointPrimitiveState_6_0v(mag, state);
    break;

   case 84:
    perturbAsmJointPrimitiveState_7_0(mag, state);
    break;

   case 85:
    perturbAsmJointPrimitiveState_7_0v(mag, state);
    break;

   case 168:
    perturbAsmJointPrimitiveState_14_0(mag, state);
    break;

   case 169:
    perturbAsmJointPrimitiveState_14_0v(mag, state);
    break;

   case 180:
    perturbAsmJointPrimitiveState_15_0(mag, state);
    break;

   case 181:
    perturbAsmJointPrimitiveState_15_0v(mag, state);
    break;

   case 192:
    perturbAsmJointPrimitiveState_16_0(mag, state);
    break;

   case 193:
    perturbAsmJointPrimitiveState_16_0v(mag, state);
    break;

   case 204:
    perturbAsmJointPrimitiveState_17_0(mag, state);
    break;

   case 205:
    perturbAsmJointPrimitiveState_17_0v(mag, state);
    break;

   case 216:
    perturbAsmJointPrimitiveState_18_0(mag, state);
    break;

   case 217:
    perturbAsmJointPrimitiveState_18_0v(mag, state);
    break;

   case 228:
    perturbAsmJointPrimitiveState_19_0(mag, state);
    break;

   case 229:
    perturbAsmJointPrimitiveState_19_0v(mag, state);
    break;
  }
}

void dual_arm_description_elfin3_ac3677bf_1_computePosDofBlendMatrix(const void *
  mech, size_t stageIdx, size_t primIdx, const double *state, int partialType,
  double *matrix)
{
  (void) mech;
  (void) stageIdx;
  (void) primIdx;
  (void) state;
  (void) partialType;
  (void) matrix;
  switch ((stageIdx * 6 + primIdx))
  {
  }
}

void dual_arm_description_elfin3_ac3677bf_1_computeVelDofBlendMatrix(const void *
  mech, size_t stageIdx, size_t primIdx, const double *state, int partialType,
  double *matrix)
{
  (void) mech;
  (void) stageIdx;
  (void) primIdx;
  (void) state;
  (void) partialType;
  (void) matrix;
  switch ((stageIdx * 6 + primIdx))
  {
  }
}

void dual_arm_description_elfin3_ac3677bf_1_projectPartiallyTargetedPos(const
  void *mech, size_t stageIdx, size_t primIdx, const double *origState, int
  partialType, double *state)
{
  (void) mech;
  (void) stageIdx;
  (void) primIdx;
  (void) origState;
  (void) partialType;
  (void) state;
  switch ((stageIdx * 6 + primIdx))
  {
  }
}

void dual_arm_description_elfin3_ac3677bf_1_propagateMotion(const void *mech,
  const RuntimeDerivedValuesBundle *rtdv, const double *state, double
  *motionData)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  double xx[203];
  (void) mech;
  (void) rtdvd;
  (void) rtdvi;
  xx[0] = - 1.0;
  xx[1] = 0.0;
  xx[2] = 0.6;
  xx[3] = - 0.6948285626019216;
  xx[4] = - 4.352436018303482e-3;
  xx[5] = - 6.157386375227927e-3;
  xx[6] = - 0.7191358783194456;
  xx[7] = 6.09847721085e-3;
  xx[8] = 4.76057496448001e-4;
  xx[9] = 0.0271227961552;
  xx[10] = - 0.6979145087647645;
  xx[11] = - 0.6826131480185803;
  xx[12] = 0.1637777171662477;
  xx[13] = - 0.1418854748295762;
  xx[14] = 0.5;
  xx[15] = xx[14] * state[0];
  xx[16] = 0.4198017127376561;
  xx[17] = sin(xx[15]);
  xx[18] = 0.9076157641514011;
  xx[19] = 3.829443819030054e-4;
  xx[20] = cos(xx[15]);
  xx[21] = xx[16] * xx[17];
  xx[22] = xx[18] * xx[17];
  xx[23] = - (xx[19] * xx[17]);
  pm_math_Quaternion_compose_ra(xx + 10, xx + 20, xx + 24);
  xx[15] = 2.749609299682847e-4;
  xx[20] = - 0.03297747869347332;
  xx[21] = - 0.1171349422801354;
  xx[22] = 5.668785353956223e-5;
  pm_math_Quaternion_xform_ra(xx + 24, xx + 20, xx + 28);
  xx[17] = 6.168340602935457e-3;
  xx[23] = 3.785067420599249e-3;
  xx[31] = - 0.9707613025441904;
  xx[32] = 2.273019231891632e-4;
  xx[33] = - 4.762859081618915e-4;
  xx[34] = 0.2400462767223795;
  xx[35] = xx[14] * state[2];
  xx[36] = 0.998668953730711;
  xx[37] = sin(xx[35]);
  xx[38] = 0.05157719986120929;
  xx[39] = 3.366138514833139e-4;
  xx[40] = cos(xx[35]);
  xx[41] = - (xx[36] * xx[37]);
  xx[42] = - (xx[38] * xx[37]);
  xx[43] = - (xx[39] * xx[37]);
  pm_math_Quaternion_compose_ra(xx + 31, xx + 40, xx + 44);
  xx[35] = 0.02763071829666271;
  xx[40] = 0.04256841968171866;
  xx[41] = - 0.1197386548223538;
  xx[42] = 2.091409224629965e-5;
  pm_math_Quaternion_xform_ra(xx + 44, xx + 40, xx + 48);
  xx[37] = - (xx[35] + xx[48]);
  xx[43] = 0.05833073046101456;
  xx[51] = xx[43] - xx[49];
  xx[52] = 3.010299393617535e-5;
  xx[48] = xx[52] - xx[50];
  xx[53] = - 1.83016066734867e-4;
  xx[54] = 0.9802356877724999;
  xx[55] = - 0.1978317543146646;
  xx[56] = 7.482693876603892e-4;
  xx[49] = xx[14] * state[4];
  xx[50] = 0.9004937907864681;
  xx[57] = sin(xx[49]);
  xx[58] = 0.4348672018757338;
  xx[59] = 1.203946754333773e-3;
  xx[60] = cos(xx[49]);
  xx[61] = xx[50] * xx[57];
  xx[62] = - (xx[58] * xx[57]);
  xx[63] = xx[59] * xx[57];
  pm_math_Quaternion_compose_ra(xx + 53, xx + 60, xx + 64);
  xx[49] = 0.02884886232514638;
  xx[60] = - 0.02983892791273059;
  xx[61] = 0.05632221940670828;
  xx[62] = - 3.784563939430732e-5;
  pm_math_Quaternion_xform_ra(xx + 64, xx + 60, xx + 68);
  xx[57] = xx[49] - xx[68];
  xx[63] = 0.1459072928805195;
  xx[71] = xx[63] - xx[69];
  xx[72] = 8.583698525842253e-5;
  xx[68] = xx[72] - xx[70];
  xx[73] = 2.730265565366041e-4;
  xx[74] = - 0.9046591899947137;
  xx[75] = 0.4261354975038752;
  xx[76] = - 4.617160743157628e-4;
  xx[69] = xx[14] * state[6];
  xx[70] = 0.4173639983444417;
  xx[77] = sin(xx[69]);
  xx[78] = 0.9087393500695344;
  xx[79] = 2.941447633202365e-4;
  xx[80] = cos(xx[69]);
  xx[81] = xx[70] * xx[77];
  xx[82] = xx[78] * xx[77];
  xx[83] = - (xx[79] * xx[77]);
  pm_math_Quaternion_compose_ra(xx + 73, xx + 80, xx + 84);
  xx[69] = 0.01363882866314441;
  xx[80] = 0.01103874726603755;
  xx[81] = - 0.1151369776954721;
  xx[82] = 1.626992565600905e-5;
  pm_math_Quaternion_xform_ra(xx + 84, xx + 80, xx + 88);
  xx[77] = - (xx[69] + xx[88]);
  xx[83] = 0.06835916444686833;
  xx[91] = - (xx[83] + xx[89]);
  xx[92] = 1.754985358408451e-5;
  xx[88] = xx[92] - xx[90];
  xx[93] = 9.608374264537256e-5;
  xx[94] = 0.9086529482491437;
  xx[95] = - 0.4175521303007125;
  xx[96] = - 1.699629098505899e-4;
  xx[89] = xx[14] * state[8];
  xx[90] = 0.9085665273046096;
  xx[97] = sin(xx[89]);
  xx[98] = 0.4177401854408147;
  xx[99] = 5.412500302615086e-5;
  xx[100] = cos(xx[89]);
  xx[101] = xx[90] * xx[97];
  xx[102] = - (xx[98] * xx[97]);
  xx[103] = - (xx[99] * xx[97]);
  pm_math_Quaternion_compose_ra(xx + 93, xx + 100, xx + 104);
  xx[89] = 0.102345469183851;
  xx[100] = 0.02967635462186852;
  xx[101] = 0.02655215991063817;
  xx[102] = - 5.08033196570066e-6;
  pm_math_Quaternion_xform_ra(xx + 104, xx + 100, xx + 108);
  xx[97] = xx[89] - xx[108];
  xx[103] = 0.08366792991923984;
  xx[111] = xx[103] - xx[109];
  xx[112] = 4.80801242153586e-5;
  xx[108] = - (xx[112] + xx[110]);
  xx[113] = - 0.2823941536003277;
  xx[114] = - 0.160678971827912;
  xx[115] = - 0.8876962837926387;
  xx[116] = 0.3262378239343483;
  xx[109] = xx[14] * state[10];
  xx[110] = 0.2377045307594248;
  xx[117] = sin(xx[109]);
  xx[118] = 0.8644414716292097;
  xx[119] = 0.4429870180761148;
  xx[120] = cos(xx[109]);
  xx[121] = xx[110] * xx[117];
  xx[122] = - (xx[118] * xx[117]);
  xx[123] = xx[119] * xx[117];
  pm_math_Quaternion_compose_ra(xx + 113, xx + 120, xx + 124);
  xx[109] = 0.01481297442664439;
  xx[120] = - 9.242712596888886e-3;
  xx[121] = 0.03695803735077095;
  xx[122] = - 0.01929154759500469;
  pm_math_Quaternion_xform_ra(xx + 124, xx + 120, xx + 128);
  xx[117] = - (xx[109] + xx[128]);
  xx[123] = 0.07021017513093733;
  xx[131] = - (xx[123] + xx[129]);
  xx[132] = 5.787742170686375e-6;
  xx[128] = xx[132] - xx[130];
  xx[129] = - 0.7363122492886682;
  xx[130] = - 0.5108588248374607;
  xx[133] = 0.1323999699683928;
  xx[134] = - 0.4234829165214573;
  xx[135] = 0.01238839970221879;
  xx[136] = - 0.04170613656748711;
  xx[137] = 0.02102027104992178;
  xx[138] = 0.0145;
  xx[139] = 0.0175;
  xx[140] = 3.5e-3;
  xx[141] = xx[14] * state[12];
  xx[142] = sin(xx[141]);
  xx[143] = cos(xx[141]);
  xx[144] = xx[16] * xx[142];
  xx[145] = xx[18] * xx[142];
  xx[146] = - (xx[19] * xx[142]);
  pm_math_Quaternion_compose_ra(xx + 10, xx + 143, xx + 147);
  pm_math_Quaternion_xform_ra(xx + 147, xx + 20, xx + 10);
  xx[13] = xx[14] * state[14];
  xx[20] = sin(xx[13]);
  xx[141] = cos(xx[13]);
  xx[142] = - (xx[36] * xx[20]);
  xx[143] = - (xx[38] * xx[20]);
  xx[144] = - (xx[39] * xx[20]);
  pm_math_Quaternion_compose_ra(xx + 31, xx + 141, xx + 151);
  pm_math_Quaternion_xform_ra(xx + 151, xx + 40, xx + 20);
  xx[13] = - (xx[35] + xx[20]);
  xx[31] = xx[43] - xx[21];
  xx[20] = xx[52] - xx[22];
  xx[21] = xx[14] * state[16];
  xx[22] = sin(xx[21]);
  xx[32] = cos(xx[21]);
  xx[33] = xx[50] * xx[22];
  xx[34] = - (xx[58] * xx[22]);
  xx[35] = xx[59] * xx[22];
  pm_math_Quaternion_compose_ra(xx + 53, xx + 32, xx + 40);
  pm_math_Quaternion_xform_ra(xx + 40, xx + 60, xx + 32);
  xx[21] = xx[49] - xx[32];
  xx[22] = xx[63] - xx[33];
  xx[32] = xx[72] - xx[34];
  xx[33] = xx[14] * state[18];
  xx[34] = sin(xx[33]);
  xx[52] = cos(xx[33]);
  xx[53] = xx[70] * xx[34];
  xx[54] = xx[78] * xx[34];
  xx[55] = - (xx[79] * xx[34]);
  pm_math_Quaternion_compose_ra(xx + 73, xx + 52, xx + 60);
  pm_math_Quaternion_xform_ra(xx + 60, xx + 80, xx + 33);
  xx[49] = - (xx[69] + xx[33]);
  xx[52] = - (xx[83] + xx[34]);
  xx[33] = xx[92] - xx[35];
  xx[34] = xx[14] * state[20];
  xx[35] = sin(xx[34]);
  xx[53] = cos(xx[34]);
  xx[54] = xx[90] * xx[35];
  xx[55] = - (xx[98] * xx[35]);
  xx[56] = - (xx[99] * xx[35]);
  pm_math_Quaternion_compose_ra(xx + 93, xx + 53, xx + 72);
  pm_math_Quaternion_xform_ra(xx + 72, xx + 100, xx + 53);
  xx[34] = xx[89] - xx[53];
  xx[35] = xx[103] - xx[54];
  xx[53] = - (xx[112] + xx[55]);
  xx[54] = xx[14] * state[22];
  xx[14] = sin(xx[54]);
  xx[80] = cos(xx[54]);
  xx[81] = xx[110] * xx[14];
  xx[82] = - (xx[118] * xx[14]);
  xx[83] = xx[119] * xx[14];
  pm_math_Quaternion_compose_ra(xx + 113, xx + 80, xx + 92);
  pm_math_Quaternion_xform_ra(xx + 92, xx + 120, xx + 54);
  xx[14] = - (xx[109] + xx[54]);
  xx[69] = - (xx[123] + xx[55]);
  xx[54] = xx[132] - xx[56];
  xx[55] = xx[16] * state[1];
  xx[56] = xx[18] * state[1];
  xx[76] = - (xx[19] * state[1]);
  xx[80] = 6.594621437701813e-6;
  xx[81] = xx[80] * state[1];
  xx[82] = 1.116911781233795e-5;
  xx[83] = xx[82] * state[1];
  xx[89] = 0.01924256986646399;
  xx[96] = xx[89] * state[1];
  xx[100] = xx[55];
  xx[101] = xx[56];
  xx[102] = xx[76];
  pm_math_Quaternion_inverseXform_ra(xx + 44, xx + 100, xx + 112);
  xx[103] = xx[112] - xx[36] * state[3];
  xx[109] = xx[113] - xx[38] * state[3];
  xx[112] = xx[114] - xx[39] * state[3];
  xx[113] = xx[37];
  xx[114] = xx[51];
  xx[115] = xx[48];
  pm_math_Vector3_cross_ra(xx + 100, xx + 113, xx + 120);
  xx[100] = xx[120] - xx[81];
  xx[101] = xx[121] + xx[83];
  xx[102] = xx[122] + xx[96];
  pm_math_Quaternion_inverseXform_ra(xx + 44, xx + 100, xx + 113);
  xx[100] = 4.138438008688676e-5;
  xx[101] = xx[113] + xx[100] * state[3];
  xx[102] = 6.557134921218227e-6;
  xx[116] = xx[114] - xx[102] * state[3];
  xx[113] = 0.1217748370222627;
  xx[114] = xx[115] - xx[113] * state[3];
  xx[120] = xx[103];
  xx[121] = xx[109];
  xx[122] = xx[112];
  pm_math_Quaternion_inverseXform_ra(xx + 64, xx + 120, xx + 141);
  xx[115] = xx[141] + xx[50] * state[5];
  xx[123] = xx[142] - xx[58] * state[5];
  xx[132] = xx[143] + xx[59] * state[5];
  xx[141] = xx[57];
  xx[142] = xx[71];
  xx[143] = xx[68];
  pm_math_Vector3_cross_ra(xx + 120, xx + 141, xx + 144);
  xx[120] = xx[144] + xx[101];
  xx[121] = xx[145] + xx[116];
  xx[122] = xx[146] + xx[114];
  pm_math_Quaternion_inverseXform_ra(xx + 64, xx + 120, xx + 141);
  xx[120] = 5.135112594498064e-5;
  xx[121] = xx[141] + xx[120] * state[5];
  xx[122] = 1.844717130413935e-6;
  xx[144] = xx[142] + xx[122] * state[5];
  xx[141] = 0.03774183777067304;
  xx[142] = xx[143] - xx[141] * state[5];
  xx[155] = xx[115];
  xx[156] = xx[123];
  xx[157] = xx[132];
  pm_math_Quaternion_inverseXform_ra(xx + 84, xx + 155, xx + 158);
  xx[143] = xx[158] + xx[70] * state[7];
  xx[145] = xx[159] + xx[78] * state[7];
  xx[146] = xx[160] - xx[79] * state[7];
  xx[158] = xx[77];
  xx[159] = xx[91];
  xx[160] = xx[88];
  pm_math_Vector3_cross_ra(xx + 155, xx + 158, xx + 161);
  xx[155] = xx[161] + xx[121];
  xx[156] = xx[162] + xx[144];
  xx[157] = xx[163] + xx[142];
  pm_math_Quaternion_inverseXform_ra(xx + 84, xx + 155, xx + 158);
  xx[155] = 1.908181738732069e-5;
  xx[156] = xx[158] + xx[155] * state[7];
  xx[157] = 1.003747092647927e-5;
  xx[161] = xx[159] + xx[157] * state[7];
  xx[158] = 0.05808537338439786;
  xx[159] = xx[160] + xx[158] * state[7];
  xx[162] = xx[143];
  xx[163] = xx[145];
  xx[164] = xx[146];
  pm_math_Quaternion_inverseXform_ra(xx + 104, xx + 162, xx + 165);
  xx[160] = xx[165] + xx[90] * state[9];
  xx[168] = xx[166] - xx[98] * state[9];
  xx[165] = xx[167] - xx[99] * state[9];
  xx[169] = xx[97];
  xx[170] = xx[111];
  xx[171] = xx[108];
  pm_math_Vector3_cross_ra(xx + 162, xx + 169, xx + 172);
  xx[162] = xx[172] + xx[156];
  xx[163] = xx[173] + xx[161];
  xx[164] = xx[174] + xx[159];
  pm_math_Quaternion_inverseXform_ra(xx + 104, xx + 162, xx + 169);
  xx[162] = 3.559394552966825e-6;
  xx[163] = xx[169] - xx[162] * state[9];
  xx[164] = 3.00958678791749e-6;
  xx[166] = xx[170] - xx[164] * state[9];
  xx[167] = 0.03652140960539194;
  xx[169] = xx[171] - xx[167] * state[9];
  xx[170] = xx[160];
  xx[171] = xx[168];
  xx[172] = xx[165];
  pm_math_Quaternion_inverseXform_ra(xx + 124, xx + 170, xx + 173);
  xx[176] = xx[173] + xx[110] * state[11];
  xx[177] = xx[174] - xx[118] * state[11];
  xx[173] = xx[175] + xx[119] * state[11];
  xx[178] = xx[117];
  xx[179] = xx[131];
  xx[180] = xx[128];
  pm_math_Vector3_cross_ra(xx + 170, xx + 178, xx + 181);
  xx[170] = xx[181] + xx[163];
  xx[171] = xx[182] + xx[166];
  xx[172] = xx[183] + xx[169];
  pm_math_Quaternion_inverseXform_ra(xx + 124, xx + 170, xx + 178);
  xx[170] = 3.044830330670989e-4;
  xx[171] = xx[178] - xx[170] * state[11];
  xx[172] = 4.912865764633489e-4;
  xx[174] = xx[179] - xx[172] * state[11];
  xx[175] = 7.953088471538416e-4;
  xx[178] = xx[180] - xx[175] * state[11];
  xx[179] = xx[129];
  xx[180] = xx[130];
  xx[181] = xx[133];
  xx[182] = xx[134];
  xx[183] = xx[176];
  xx[184] = xx[177];
  xx[185] = xx[173];
  pm_math_Quaternion_inverseXform_ra(xx + 179, xx + 183, xx + 186);
  pm_math_Vector3_cross_ra(xx + 183, xx + 135, xx + 189);
  xx[183] = xx[189] + xx[171];
  xx[184] = xx[190] + xx[174];
  xx[185] = xx[191] + xx[178];
  pm_math_Quaternion_inverseXform_ra(xx + 179, xx + 183, xx + 189);
  xx[183] = xx[138] * xx[187] + xx[189];
  xx[184] = xx[190] - xx[138] * xx[186];
  xx[185] = xx[139] * xx[187] + xx[183];
  xx[192] = xx[184] - xx[139] * xx[186];
  xx[193] = xx[16] * state[13];
  xx[16] = xx[18] * state[13];
  xx[18] = - (xx[19] * state[13]);
  xx[19] = xx[80] * state[13];
  xx[80] = xx[82] * state[13];
  xx[82] = xx[89] * state[13];
  xx[194] = xx[193];
  xx[195] = xx[16];
  xx[196] = xx[18];
  pm_math_Quaternion_inverseXform_ra(xx + 151, xx + 194, xx + 197);
  xx[89] = xx[197] - xx[36] * state[15];
  xx[36] = xx[198] - xx[38] * state[15];
  xx[38] = xx[199] - xx[39] * state[15];
  xx[197] = xx[13];
  xx[198] = xx[31];
  xx[199] = xx[20];
  pm_math_Vector3_cross_ra(xx + 194, xx + 197, xx + 200);
  xx[194] = xx[200] - xx[19];
  xx[195] = xx[201] + xx[80];
  xx[196] = xx[202] + xx[82];
  pm_math_Quaternion_inverseXform_ra(xx + 151, xx + 194, xx + 197);
  xx[39] = xx[197] + xx[100] * state[15];
  xx[100] = xx[198] - xx[102] * state[15];
  xx[102] = xx[199] - xx[113] * state[15];
  xx[194] = xx[89];
  xx[195] = xx[36];
  xx[196] = xx[38];
  pm_math_Quaternion_inverseXform_ra(xx + 40, xx + 194, xx + 197);
  xx[113] = xx[197] + xx[50] * state[17];
  xx[50] = xx[198] - xx[58] * state[17];
  xx[58] = xx[199] + xx[59] * state[17];
  xx[197] = xx[21];
  xx[198] = xx[22];
  xx[199] = xx[32];
  pm_math_Vector3_cross_ra(xx + 194, xx + 197, xx + 200);
  xx[194] = xx[200] + xx[39];
  xx[195] = xx[201] + xx[100];
  xx[196] = xx[202] + xx[102];
  pm_math_Quaternion_inverseXform_ra(xx + 40, xx + 194, xx + 197);
  xx[59] = xx[197] + xx[120] * state[17];
  xx[120] = xx[198] + xx[122] * state[17];
  xx[122] = xx[199] - xx[141] * state[17];
  xx[194] = xx[113];
  xx[195] = xx[50];
  xx[196] = xx[58];
  pm_math_Quaternion_inverseXform_ra(xx + 60, xx + 194, xx + 197);
  xx[141] = xx[197] + xx[70] * state[19];
  xx[70] = xx[198] + xx[78] * state[19];
  xx[78] = xx[199] - xx[79] * state[19];
  xx[197] = xx[49];
  xx[198] = xx[52];
  xx[199] = xx[33];
  pm_math_Vector3_cross_ra(xx + 194, xx + 197, xx + 200);
  xx[194] = xx[200] + xx[59];
  xx[195] = xx[201] + xx[120];
  xx[196] = xx[202] + xx[122];
  pm_math_Quaternion_inverseXform_ra(xx + 60, xx + 194, xx + 197);
  xx[79] = xx[197] + xx[155] * state[19];
  xx[155] = xx[198] + xx[157] * state[19];
  xx[157] = xx[199] + xx[158] * state[19];
  xx[194] = xx[141];
  xx[195] = xx[70];
  xx[196] = xx[78];
  pm_math_Quaternion_inverseXform_ra(xx + 72, xx + 194, xx + 197);
  xx[158] = xx[197] + xx[90] * state[21];
  xx[90] = xx[198] - xx[98] * state[21];
  xx[98] = xx[199] - xx[99] * state[21];
  xx[197] = xx[34];
  xx[198] = xx[35];
  xx[199] = xx[53];
  pm_math_Vector3_cross_ra(xx + 194, xx + 197, xx + 200);
  xx[194] = xx[200] + xx[79];
  xx[195] = xx[201] + xx[155];
  xx[196] = xx[202] + xx[157];
  pm_math_Quaternion_inverseXform_ra(xx + 72, xx + 194, xx + 197);
  xx[99] = xx[197] - xx[162] * state[21];
  xx[162] = xx[198] - xx[164] * state[21];
  xx[164] = xx[199] - xx[167] * state[21];
  xx[194] = xx[158];
  xx[195] = xx[90];
  xx[196] = xx[98];
  pm_math_Quaternion_inverseXform_ra(xx + 92, xx + 194, xx + 197);
  xx[167] = xx[197] + xx[110] * state[23];
  xx[110] = xx[198] - xx[118] * state[23];
  xx[118] = xx[199] + xx[119] * state[23];
  xx[197] = xx[14];
  xx[198] = xx[69];
  xx[199] = xx[54];
  pm_math_Vector3_cross_ra(xx + 194, xx + 197, xx + 200);
  xx[194] = xx[200] + xx[99];
  xx[195] = xx[201] + xx[162];
  xx[196] = xx[202] + xx[164];
  pm_math_Quaternion_inverseXform_ra(xx + 92, xx + 194, xx + 197);
  xx[119] = xx[197] - xx[170] * state[23];
  xx[170] = xx[198] - xx[172] * state[23];
  xx[172] = xx[199] - xx[175] * state[23];
  xx[194] = xx[167];
  xx[195] = xx[110];
  xx[196] = xx[118];
  pm_math_Quaternion_inverseXform_ra(xx + 179, xx + 194, xx + 197);
  pm_math_Vector3_cross_ra(xx + 194, xx + 135, xx + 200);
  xx[194] = xx[200] + xx[119];
  xx[195] = xx[201] + xx[170];
  xx[196] = xx[202] + xx[172];
  pm_math_Quaternion_inverseXform_ra(xx + 179, xx + 194, xx + 200);
  xx[175] = xx[138] * xx[198] + xx[200];
  xx[179] = xx[201] - xx[138] * xx[197];
  xx[180] = xx[139] * xx[198] + xx[175];
  xx[181] = xx[179] - xx[139] * xx[197];
  motionData[0] = xx[0];
  motionData[1] = xx[1];
  motionData[2] = xx[1];
  motionData[3] = xx[1];
  motionData[4] = xx[2];
  motionData[5] = xx[1];
  motionData[6] = xx[1];
  motionData[7] = xx[3];
  motionData[8] = xx[4];
  motionData[9] = xx[5];
  motionData[10] = xx[6];
  motionData[11] = xx[7];
  motionData[12] = xx[8];
  motionData[13] = xx[9];
  motionData[14] = xx[24];
  motionData[15] = xx[25];
  motionData[16] = xx[26];
  motionData[17] = xx[27];
  motionData[18] = - (xx[15] + xx[28]);
  motionData[19] = xx[17] - xx[29];
  motionData[20] = xx[23] - xx[30];
  motionData[21] = xx[44];
  motionData[22] = xx[45];
  motionData[23] = xx[46];
  motionData[24] = xx[47];
  motionData[25] = xx[37];
  motionData[26] = xx[51];
  motionData[27] = xx[48];
  motionData[28] = xx[64];
  motionData[29] = xx[65];
  motionData[30] = xx[66];
  motionData[31] = xx[67];
  motionData[32] = xx[57];
  motionData[33] = xx[71];
  motionData[34] = xx[68];
  motionData[35] = xx[84];
  motionData[36] = xx[85];
  motionData[37] = xx[86];
  motionData[38] = xx[87];
  motionData[39] = xx[77];
  motionData[40] = xx[91];
  motionData[41] = xx[88];
  motionData[42] = xx[104];
  motionData[43] = xx[105];
  motionData[44] = xx[106];
  motionData[45] = xx[107];
  motionData[46] = xx[97];
  motionData[47] = xx[111];
  motionData[48] = xx[108];
  motionData[49] = xx[124];
  motionData[50] = xx[125];
  motionData[51] = xx[126];
  motionData[52] = xx[127];
  motionData[53] = xx[117];
  motionData[54] = xx[131];
  motionData[55] = xx[128];
  motionData[56] = xx[129];
  motionData[57] = xx[130];
  motionData[58] = xx[133];
  motionData[59] = xx[134];
  motionData[60] = xx[135];
  motionData[61] = xx[136];
  motionData[62] = xx[137];
  motionData[63] = xx[0];
  motionData[64] = xx[1];
  motionData[65] = xx[1];
  motionData[66] = xx[1];
  motionData[67] = xx[1];
  motionData[68] = xx[1];
  motionData[69] = xx[138];
  motionData[70] = xx[0];
  motionData[71] = xx[1];
  motionData[72] = xx[1];
  motionData[73] = xx[1];
  motionData[74] = xx[1];
  motionData[75] = xx[1];
  motionData[76] = xx[139];
  motionData[77] = xx[0];
  motionData[78] = xx[1];
  motionData[79] = xx[1];
  motionData[80] = xx[1];
  motionData[81] = xx[1];
  motionData[82] = xx[1];
  motionData[83] = xx[140];
  motionData[84] = xx[0];
  motionData[85] = xx[1];
  motionData[86] = xx[1];
  motionData[87] = xx[1];
  motionData[88] = - xx[2];
  motionData[89] = xx[1];
  motionData[90] = xx[1];
  motionData[91] = xx[3];
  motionData[92] = xx[4];
  motionData[93] = xx[5];
  motionData[94] = xx[6];
  motionData[95] = xx[7];
  motionData[96] = xx[8];
  motionData[97] = xx[9];
  motionData[98] = xx[147];
  motionData[99] = xx[148];
  motionData[100] = xx[149];
  motionData[101] = xx[150];
  motionData[102] = - (xx[15] + xx[10]);
  motionData[103] = xx[17] - xx[11];
  motionData[104] = xx[23] - xx[12];
  motionData[105] = xx[151];
  motionData[106] = xx[152];
  motionData[107] = xx[153];
  motionData[108] = xx[154];
  motionData[109] = xx[13];
  motionData[110] = xx[31];
  motionData[111] = xx[20];
  motionData[112] = xx[40];
  motionData[113] = xx[41];
  motionData[114] = xx[42];
  motionData[115] = xx[43];
  motionData[116] = xx[21];
  motionData[117] = xx[22];
  motionData[118] = xx[32];
  motionData[119] = xx[60];
  motionData[120] = xx[61];
  motionData[121] = xx[62];
  motionData[122] = xx[63];
  motionData[123] = xx[49];
  motionData[124] = xx[52];
  motionData[125] = xx[33];
  motionData[126] = xx[72];
  motionData[127] = xx[73];
  motionData[128] = xx[74];
  motionData[129] = xx[75];
  motionData[130] = xx[34];
  motionData[131] = xx[35];
  motionData[132] = xx[53];
  motionData[133] = xx[92];
  motionData[134] = xx[93];
  motionData[135] = xx[94];
  motionData[136] = xx[95];
  motionData[137] = xx[14];
  motionData[138] = xx[69];
  motionData[139] = xx[54];
  motionData[140] = xx[129];
  motionData[141] = xx[130];
  motionData[142] = xx[133];
  motionData[143] = xx[134];
  motionData[144] = xx[135];
  motionData[145] = xx[136];
  motionData[146] = xx[137];
  motionData[147] = xx[0];
  motionData[148] = xx[1];
  motionData[149] = xx[1];
  motionData[150] = xx[1];
  motionData[151] = xx[1];
  motionData[152] = xx[1];
  motionData[153] = xx[138];
  motionData[154] = xx[0];
  motionData[155] = xx[1];
  motionData[156] = xx[1];
  motionData[157] = xx[1];
  motionData[158] = xx[1];
  motionData[159] = xx[1];
  motionData[160] = xx[139];
  motionData[161] = xx[0];
  motionData[162] = xx[1];
  motionData[163] = xx[1];
  motionData[164] = xx[1];
  motionData[165] = xx[1];
  motionData[166] = xx[1];
  motionData[167] = xx[140];
  motionData[168] = xx[1];
  motionData[169] = xx[1];
  motionData[170] = xx[1];
  motionData[171] = xx[1];
  motionData[172] = xx[1];
  motionData[173] = xx[1];
  motionData[174] = xx[1];
  motionData[175] = xx[1];
  motionData[176] = xx[1];
  motionData[177] = xx[1];
  motionData[178] = xx[1];
  motionData[179] = xx[1];
  motionData[180] = xx[55];
  motionData[181] = xx[56];
  motionData[182] = xx[76];
  motionData[183] = - xx[81];
  motionData[184] = xx[83];
  motionData[185] = xx[96];
  motionData[186] = xx[103];
  motionData[187] = xx[109];
  motionData[188] = xx[112];
  motionData[189] = xx[101];
  motionData[190] = xx[116];
  motionData[191] = xx[114];
  motionData[192] = xx[115];
  motionData[193] = xx[123];
  motionData[194] = xx[132];
  motionData[195] = xx[121];
  motionData[196] = xx[144];
  motionData[197] = xx[142];
  motionData[198] = xx[143];
  motionData[199] = xx[145];
  motionData[200] = xx[146];
  motionData[201] = xx[156];
  motionData[202] = xx[161];
  motionData[203] = xx[159];
  motionData[204] = xx[160];
  motionData[205] = xx[168];
  motionData[206] = xx[165];
  motionData[207] = xx[163];
  motionData[208] = xx[166];
  motionData[209] = xx[169];
  motionData[210] = xx[176];
  motionData[211] = xx[177];
  motionData[212] = xx[173];
  motionData[213] = xx[171];
  motionData[214] = xx[174];
  motionData[215] = xx[178];
  motionData[216] = xx[186];
  motionData[217] = xx[187];
  motionData[218] = xx[188];
  motionData[219] = xx[189];
  motionData[220] = xx[190];
  motionData[221] = xx[191];
  motionData[222] = xx[186];
  motionData[223] = xx[187];
  motionData[224] = xx[188];
  motionData[225] = xx[183];
  motionData[226] = xx[184];
  motionData[227] = xx[191];
  motionData[228] = xx[186];
  motionData[229] = xx[187];
  motionData[230] = xx[188];
  motionData[231] = xx[185];
  motionData[232] = xx[192];
  motionData[233] = xx[191];
  motionData[234] = xx[186];
  motionData[235] = xx[187];
  motionData[236] = xx[188];
  motionData[237] = xx[140] * xx[187] + xx[185];
  motionData[238] = xx[192] - xx[140] * xx[186];
  motionData[239] = xx[191];
  motionData[240] = xx[1];
  motionData[241] = xx[1];
  motionData[242] = xx[1];
  motionData[243] = xx[1];
  motionData[244] = xx[1];
  motionData[245] = xx[1];
  motionData[246] = xx[1];
  motionData[247] = xx[1];
  motionData[248] = xx[1];
  motionData[249] = xx[1];
  motionData[250] = xx[1];
  motionData[251] = xx[1];
  motionData[252] = xx[193];
  motionData[253] = xx[16];
  motionData[254] = xx[18];
  motionData[255] = - xx[19];
  motionData[256] = xx[80];
  motionData[257] = xx[82];
  motionData[258] = xx[89];
  motionData[259] = xx[36];
  motionData[260] = xx[38];
  motionData[261] = xx[39];
  motionData[262] = xx[100];
  motionData[263] = xx[102];
  motionData[264] = xx[113];
  motionData[265] = xx[50];
  motionData[266] = xx[58];
  motionData[267] = xx[59];
  motionData[268] = xx[120];
  motionData[269] = xx[122];
  motionData[270] = xx[141];
  motionData[271] = xx[70];
  motionData[272] = xx[78];
  motionData[273] = xx[79];
  motionData[274] = xx[155];
  motionData[275] = xx[157];
  motionData[276] = xx[158];
  motionData[277] = xx[90];
  motionData[278] = xx[98];
  motionData[279] = xx[99];
  motionData[280] = xx[162];
  motionData[281] = xx[164];
  motionData[282] = xx[167];
  motionData[283] = xx[110];
  motionData[284] = xx[118];
  motionData[285] = xx[119];
  motionData[286] = xx[170];
  motionData[287] = xx[172];
  motionData[288] = xx[197];
  motionData[289] = xx[198];
  motionData[290] = xx[199];
  motionData[291] = xx[200];
  motionData[292] = xx[201];
  motionData[293] = xx[202];
  motionData[294] = xx[197];
  motionData[295] = xx[198];
  motionData[296] = xx[199];
  motionData[297] = xx[175];
  motionData[298] = xx[179];
  motionData[299] = xx[202];
  motionData[300] = xx[197];
  motionData[301] = xx[198];
  motionData[302] = xx[199];
  motionData[303] = xx[180];
  motionData[304] = xx[181];
  motionData[305] = xx[202];
  motionData[306] = xx[197];
  motionData[307] = xx[198];
  motionData[308] = xx[199];
  motionData[309] = xx[140] * xx[198] + xx[180];
  motionData[310] = xx[181] - xx[140] * xx[197];
  motionData[311] = xx[202];
}

size_t dual_arm_description_elfin3_ac3677bf_1_computeAssemblyError(const void
  *mech, const RuntimeDerivedValuesBundle *rtdv, size_t constraintIdx, const int
  *modeVector, const double *motionData, double *error)
{
  (void) mech;
  (void)rtdv;
  (void) modeVector;
  (void) motionData;
  (void) error;
  switch (constraintIdx)
  {
  }

  return 0;
}

size_t dual_arm_description_elfin3_ac3677bf_1_computeAssemblyJacobian(const void
  *mech, const RuntimeDerivedValuesBundle *rtdv, size_t constraintIdx, boolean_T
  forVelocitySatisfaction, const double *state, const int *modeVector, const
  double *motionData, double *J)
{
  (void) mech;
  (void) rtdv;
  (void) state;
  (void) modeVector;
  (void) forVelocitySatisfaction;
  (void) motionData;
  (void) J;
  switch (constraintIdx)
  {
  }

  return 0;
}

size_t dual_arm_description_elfin3_ac3677bf_1_computeFullAssemblyJacobian(const
  void *mech, const RuntimeDerivedValuesBundle *rtdv, const double *state, const
  int *modeVector, const double *motionData, double *J)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  (void) mech;
  (void) rtdvd;
  (void) rtdvi;
  (void) state;
  (void) modeVector;
  (void) motionData;
  (void) J;
  return 0;
}

boolean_T dual_arm_description_elfin3_ac3677bf_1_isInKinematicSingularity(const
  void *mech, const RuntimeDerivedValuesBundle *rtdv, size_t constraintIdx,
  const int *modeVector, const double *motionData)
{
  (void) mech;
  (void) rtdv;
  (void) modeVector;
  (void) motionData;
  switch (constraintIdx)
  {
  }

  return 0;
}

void dual_arm_description_elfin3_ac3677bf_1_convertStateVector(const void
  *asmMech, const RuntimeDerivedValuesBundle *rtdv, const void *simMech, const
  double *asmState, const int *asmModeVector, const int *simModeVector, double
  *simState)
{
  const double *rtdvd = rtdv->mDoubles.mValues;
  const int *rtdvi = rtdv->mInts.mValues;
  (void) asmMech;
  (void) rtdvd;
  (void) rtdvi;
  (void) simMech;
  (void) asmModeVector;
  (void) simModeVector;
  simState[0] = asmState[0];
  simState[1] = asmState[1];
  simState[2] = asmState[2];
  simState[3] = asmState[3];
  simState[4] = asmState[4];
  simState[5] = asmState[5];
  simState[6] = asmState[6];
  simState[7] = asmState[7];
  simState[8] = asmState[8];
  simState[9] = asmState[9];
  simState[10] = asmState[10];
  simState[11] = asmState[11];
  simState[12] = asmState[12];
  simState[13] = asmState[13];
  simState[14] = asmState[14];
  simState[15] = asmState[15];
  simState[16] = asmState[16];
  simState[17] = asmState[17];
  simState[18] = asmState[18];
  simState[19] = asmState[19];
  simState[20] = asmState[20];
  simState[21] = asmState[21];
  simState[22] = asmState[22];
  simState[23] = asmState[23];
}
