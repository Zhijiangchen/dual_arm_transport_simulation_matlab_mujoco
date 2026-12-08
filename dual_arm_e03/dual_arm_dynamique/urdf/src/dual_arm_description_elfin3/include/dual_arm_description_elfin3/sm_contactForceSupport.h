#ifndef __sm_contactForceSupport_h__
#define __sm_contactForceSupport_h__
#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */
void sm_core_compiler_computeContactWrenches(int32_T pointFlag,size_t
numProximityInfos,boolean_T isValid,const real_T*dists,const pm_math_Vector3*
extremePointsBase,const pm_math_Vector3*extremePointsFoll,const pm_math_Vector3
*normalsBase,const pm_math_Vector3*normalsFoll,const pm_math_Transform3*Bapp,
const pm_math_Transform3*Fapp,const pm_math_Transform3*Bfull,const
pm_math_Transform3*Ffull,const pm_math_SpatialVector*VbBase,const
pm_math_SpatialVector*VbFoll,int normalForceMode,int frictionalForceMode,
real_T springConstant,real_T damperConstant,real_T transRegWidth,real_T
coeffDynamicFric,real_T staticFricMult,real_T velocityDivisor,const real_T*
normalForceInput,const real_T*frictionalForceInput,pm_math_SpatialVector*
baseContactWrench,pm_math_SpatialVector*follContactWrench);void
sm_core_compiler_computeContactOutputs(uint32_T kinDynFlags,int32_T pointFlag,
real_T dist,const real_T*extremePointBase0,const real_T*extremePointFoll0,
const real_T*normalBase0,const real_T*normalFoll0,const real_T*Bapp,const
real_T*Fapp,const real_T*Bfull,const real_T*Ffull,const real_T*VbBase,const
real_T*VbFoll,int normalForceMode,int frictionalForceMode,real_T springConstant
,real_T damperConstant,real_T transRegWidth,real_T coeffDynamicFric,real_T
staticFricMult,real_T velocityDivisor,const real_T*normalForceInput,const
real_T*frictionalForceInput,real_T*baseTranslation,real_T*follTranslation,
real_T*baseRotation,real_T*follRotation,real_T*normalVelocity,real_T*
tangentialVelocity,real_T*normalForce,real_T*frictionalForceMag);
#ifdef __cplusplus
}
#endif /* __cplusplus */
#endif /* __sm_contactForceSupport_h__ */
