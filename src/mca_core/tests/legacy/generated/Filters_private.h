//
// File: Filters_private.h
//
// Code generated for Simulink model 'Filters'.
//
// Model version                  : 1.10
// Simulink Coder version         : 9.1 (R2019a) 23-Nov-2018
// C/C++ source code generated on : Tue Apr  7 19:32:16 2020
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Windows64)
// Code generation objectives: Unspecified
// Validation result: Not run
//
#ifndef RTW_HEADER_Filters_private_h_
#define RTW_HEADER_Filters_private_h_
#include "rtwtypes.h"

// Private macros used by the generated code to access rtModel
#ifndef rtmIsMajorTimeStep
# define rtmIsMajorTimeStep(rtm)       (((rtm)->Timing.simTimeStep) == MAJOR_TIME_STEP)
#endif

#ifndef rtmIsMinorTimeStep
# define rtmIsMinorTimeStep(rtm)       (((rtm)->Timing.simTimeStep) == MINOR_TIME_STEP)
#endif

#ifndef rtmSetTPtr
# define rtmSetTPtr(rtm, val)          ((rtm)->Timing.t = (val))
#endif

// private model entry point functions
extern void Filters_derivatives(RT_MODEL_Filters_T *const Filters_M, real_T
  Filters_U_In, int filtersNumber);

#endif                                 // RTW_HEADER_Filters_private_h_

//
// File trailer for generated code.
//
// [EOF]
//
