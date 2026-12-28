//
// File: Filters.h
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
#ifndef RTW_HEADER_Filters_h_
#define RTW_HEADER_Filters_h_
#include <string.h>
#ifndef Filters_COMMON_INCLUDES_
# define Filters_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#endif                                 // Filters_COMMON_INCLUDES_

//#include "Filters_types.h"
#include "rt_defines.h"

// Macros for accessing real-time model data structure
#ifndef rtmGetErrorStatus
# define rtmGetErrorStatus(rtm)        ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
# define rtmSetErrorStatus(rtm, val)   ((rtm)->errorStatus = (val))
#endif

#ifndef rtmGetStopRequested
# define rtmGetStopRequested(rtm)      ((rtm)->Timing.stopRequestedFlag)
#endif

#ifndef rtmSetStopRequested
# define rtmSetStopRequested(rtm, val) ((rtm)->Timing.stopRequestedFlag = (val))
#endif

#ifndef rtmGetStopRequestedPtr
# define rtmGetStopRequestedPtr(rtm)   (&((rtm)->Timing.stopRequestedFlag))
#endif

#ifndef rtmGetT
# define rtmGetT(rtm)                  (rtmGetTPtr((rtm))[0])
#endif

#ifndef rtmGetTPtr
# define rtmGetTPtr(rtm)               ((rtm)->Timing.t)
#endif

// Continuous states (default storage)
typedef struct {
  real_T TransferFunc_CSTATE;          // '<Root>/Transfer Func'
} X_Filters_T;

// State derivatives (default storage)
typedef struct {
  real_T TransferFunc_CSTATE;          // '<Root>/Transfer Func'
} XDot_Filters_T;

// State disabled
typedef struct {
  boolean_T TransferFunc_CSTATE;       // '<Root>/Transfer Func'
} XDis_Filters_T;

#ifndef ODE3_INTG
#define ODE3_INTG

// ODE3 Integration Data
typedef struct {
  real_T *y;                           // output
  real_T *f[3];                        // derivatives
} ODE3_IntgData;

#endif

// Real-time Model Data Structure
struct RT_MODEL_Filters_T {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X_Filters_T *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  boolean_T *contStateDisabled;
  boolean_T zCCacheNeedsReset;
  boolean_T derivCacheNeedsReset;
  boolean_T CTOutputIncnstWithState;
  real_T odeY[1];
  real_T odeF[3][1];
  ODE3_IntgData intgData;
  double cutOffFrequency;

  //
  //  Sizes:
  //  The following substructure contains sizes information
  //  for many of the model attributes such as inputs, outputs,
  //  dwork, sample times, etc.

  struct {
    int_T numContStates;
    int_T numPeriodicContStates;
    int_T numSampTimes;
  } Sizes;

  //
  //  Timing:
  //  The following substructure contains information regarding
  //  the timing information for the model.

  struct {
    uint32_T clockTick0;
    time_T stepSize0;
    uint32_T clockTick1;
    SimTimeStep simTimeStep;
    boolean_T stopRequestedFlag;
    time_T *t;
    time_T tArray[2];
  } Timing;
};

typedef struct {
    double Angle_km1;
    double Angle_k;
    double Angle_kp1;
    double RefAngle_k;
    double RefAngle_kp1;
}Optimization;

typedef struct {
    double Roll;
    double Pitch;
    double Yaw;
}OutputVariablesStruct;

typedef struct {
    double Motor1;
    double Motor2;
    double Motor3;
}PLATFORMMOTION;

#ifdef __cplusplus

extern "C" {

#endif

  // Model entry point functions
  extern void Filters_initialize(RT_MODEL_Filters_T *const Filters_M, real_T
    *Filters_U_In, real_T *Filters_Y_Out, double T);
  extern void Filters_step(RT_MODEL_Filters_T *const Filters_M, real_T
    Filters_U_In, real_T *Filters_Y_Out, int filtersNumber);
  extern void Filters_terminate(RT_MODEL_Filters_T *const Filters_M);

#ifdef __cplusplus

}
#endif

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
//  '<Root>' : 'Filters'

#endif                                 // RTW_HEADER_Filters_h_

//
// File trailer for generated code.
//
// [EOF]
//
