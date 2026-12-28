//
// File: Filters.cpp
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
#include "Filters.h"
#include "Filters_private.h"

//
// This function updates continuous states using the ODE3 fixed-step
// solver algorithm
//
static void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si ,
  RT_MODEL_Filters_T *const Filters_M, real_T Filters_U_In, real_T
  *Filters_Y_Out, int filtersNumber)
{
  // Solver Matrices
  static const real_T rt_ODE3_A[3] = {
    1.0/2.0, 3.0/4.0, 1.0
  };

  static const real_T rt_ODE3_B[3][3] = {
    { 1.0/2.0, 0.0, 0.0 },

    { 0.0, 3.0/4.0, 0.0 },

    { 2.0/9.0, 1.0/3.0, 4.0/9.0 }
  };

  time_T t = rtsiGetT(si);
  time_T tnew = rtsiGetSolverStopTime(si);
  time_T h = rtsiGetStepSize(si);
  real_T *x = rtsiGetContStates(si);
  ODE3_IntgData *id = (ODE3_IntgData *)rtsiGetSolverData(si);
  real_T *y = id->y;
  real_T *f0 = id->f[0];
  real_T *f1 = id->f[1];
  real_T *f2 = id->f[2];
  real_T hB[3];
  int_T i;
  int_T nXc = 1;
  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  // Save the state values at time t in y, we'll use x as ynew.
  (void) memcpy(y, x,
                (uint_T)nXc*sizeof(real_T));

  // Assumes that rtsiSetT and ModelOutputs are up-to-date
  // f0 = f(t,y)
  rtsiSetdX(si, f0);
  Filters_derivatives(Filters_M, Filters_U_In, filtersNumber);

  // f(:,2) = feval(odefile, t + hA(1), y + f*hB(:,1), args(:)(*));
  hB[0] = h * rt_ODE3_B[0][0];
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[0]);
  rtsiSetdX(si, f1);
  Filters_step(Filters_M, Filters_U_In, Filters_Y_Out, filtersNumber);
  Filters_derivatives(Filters_M, Filters_U_In, filtersNumber);

  // f(:,3) = feval(odefile, t + hA(2), y + f*hB(:,2), args(:)(*));
  for (i = 0; i <= 1; i++) {
    hB[i] = h * rt_ODE3_B[1][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[1]);
  rtsiSetdX(si, f2);
  Filters_step(Filters_M, Filters_U_In, Filters_Y_Out, filtersNumber);
  Filters_derivatives(Filters_M, Filters_U_In, filtersNumber);

  // tnew = t + hA(3);
  // ynew = y + f*hB(:,3);
  for (i = 0; i <= 2; i++) {
    hB[i] = h * rt_ODE3_B[2][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1] + f2[i]*hB[2]);
  }

  rtsiSetT(si, tnew);
  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
}

// Model step function
void Filters_step(RT_MODEL_Filters_T *const Filters_M, real_T Filters_U_In,
                  real_T *Filters_Y_Out, int filtersNumber)
{
  X_Filters_T *Filters_X = ((X_Filters_T *) Filters_M->contStates);
  if (rtmIsMajorTimeStep(Filters_M)) {
    // set solver stop time
    rtsiSetSolverStopTime(&Filters_M->solverInfo,((Filters_M->Timing.clockTick0+
      1)*Filters_M->Timing.stepSize0));
  }                                    // end MajorTimeStep

  // Update absolute time of base rate at minor time step
  if (rtmIsMinorTimeStep(Filters_M)) {
    Filters_M->Timing.t[0] = rtsiGetT(&Filters_M->solverInfo);
  }

  // Outport: '<Root>/Out' incorporates:
  //   Inport: '<Root>/In'
  //   TransferFcn: '<Root>/Transfer Func'

  switch (filtersNumber) {
  //case 0:
  //    *Filters_Y_Out = -Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE + Filters_U_In;
  //    break;
  case 1:
      *Filters_Y_Out = -Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE + Filters_U_In;
      break;
  case 2:
      *Filters_Y_Out = Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE;
      break;
  case 3:
      *Filters_Y_Out = Filters_X->TransferFunc_CSTATE;
      break;
  }
  if (rtmIsMajorTimeStep(Filters_M)) {
      rt_ertODEUpdateContinuousStates(&Filters_M->solverInfo, Filters_M,
          Filters_U_In, Filters_Y_Out, filtersNumber);

    // Update absolute time for base rate
    // The "clockTick0" counts the number of times the code of this task has
    //  been executed. The absolute time is the multiplication of "clockTick0"
    //  and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
    //  overflow during the application lifespan selected.

    ++Filters_M->Timing.clockTick0;
    Filters_M->Timing.t[0] = rtsiGetSolverStopTime(&Filters_M->solverInfo);

    {
      // Update absolute timer for sample time: [0.001s, 0.0s]
      // The "clockTick1" counts the number of times the code of this task has
      //  been executed. The resolution of this integer timer is 0.001, which is the step size
      //  of the task. Size of "clockTick1" ensures timer will not overflow during the
      //  application lifespan selected.

      Filters_M->Timing.clockTick1++;
    }
  }                                    // end MajorTimeStep
}

// Derivatives for root system: '<Root>'
void Filters_derivatives(RT_MODEL_Filters_T *const Filters_M, real_T
  Filters_U_In, int filtersNumber)
{
  X_Filters_T *Filters_X = ((X_Filters_T *) Filters_M->contStates);
  XDot_Filters_T *_rtXdot;
  _rtXdot = ((XDot_Filters_T *) Filters_M->derivs);

  // Derivatives for TransferFcn: '<Root>/Transfer Func' incorporates:
  //   Inport: '<Root>/In'

  //switch (filtersNumber) {
  //case 0:
  //    _rtXdot->TransferFunc_CSTATE = 0.0;
  //    _rtXdot->TransferFunc_CSTATE += -Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE;
  //    break;
  //case 1:
  //    _rtXdot->TransferFunc_CSTATE = 0.0;
  //    _rtXdot->TransferFunc_CSTATE += -Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE;
  //    break;
  //case 2:
      _rtXdot->TransferFunc_CSTATE = 0.0;
      _rtXdot->TransferFunc_CSTATE += -Filters_M->cutOffFrequency * Filters_X->TransferFunc_CSTATE;
  //    break;
  //case 3:
  //    _rtXdot->TransferFunc_CSTATE = 0.0;
  //    _rtXdot->TransferFunc_CSTATE += -0.0 * Filters_X->TransferFunc_CSTATE;
  //    //_rtXdot->TransferFunc_CSTATE += -0.0 * Filters_X->TransferFunc_CSTATE;
  //    break;
  //}
  _rtXdot->TransferFunc_CSTATE += Filters_U_In;
}

// Model initialize function
void Filters_initialize(RT_MODEL_Filters_T *const Filters_M, real_T
  *Filters_U_In, real_T *Filters_Y_Out, double T)
{
  X_Filters_T *Filters_X = ((X_Filters_T *) Filters_M->contStates);

  // Registration code
  {
    // Setup solver object
    rtsiSetSimTimeStepPtr(&Filters_M->solverInfo, &Filters_M->Timing.simTimeStep);
    rtsiSetTPtr(&Filters_M->solverInfo, &rtmGetTPtr(Filters_M));
    rtsiSetStepSizePtr(&Filters_M->solverInfo, &Filters_M->Timing.stepSize0);
    rtsiSetdXPtr(&Filters_M->solverInfo, &Filters_M->derivs);
    rtsiSetContStatesPtr(&Filters_M->solverInfo, (real_T **)
                         &Filters_M->contStates);
    rtsiSetNumContStatesPtr(&Filters_M->solverInfo,
      &Filters_M->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&Filters_M->solverInfo,
      &Filters_M->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&Filters_M->solverInfo,
      &Filters_M->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&Filters_M->solverInfo,
      &Filters_M->periodicContStateRanges);
    rtsiSetErrorStatusPtr(&Filters_M->solverInfo, (&rtmGetErrorStatus(Filters_M)));
    rtsiSetRTModelPtr(&Filters_M->solverInfo, Filters_M);
  }

  rtsiSetSimTimeStep(&Filters_M->solverInfo, MAJOR_TIME_STEP);
  Filters_M->intgData.y = Filters_M->odeY;
  Filters_M->intgData.f[0] = Filters_M->odeF[0];
  Filters_M->intgData.f[1] = Filters_M->odeF[1];
  Filters_M->intgData.f[2] = Filters_M->odeF[2];
  Filters_M->contStates = ((X_Filters_T *) Filters_X);
  rtsiSetSolverData(&Filters_M->solverInfo, (void *)&Filters_M->intgData);
  rtsiSetSolverName(&Filters_M->solverInfo,"ode3");
  rtmSetTPtr(Filters_M, &Filters_M->Timing.tArray[0]);
  Filters_M->Timing.stepSize0 = T;

  // states (continuous)
  {
    (void) memset((void *)Filters_X, 0,
                  sizeof(X_Filters_T));
  }

  // external inputs
  *Filters_U_In = 0.0;

  // external outputs
  (*Filters_Y_Out) = 0.0;

  // InitializeConditions for TransferFcn: '<Root>/Transfer Func'
  Filters_X->TransferFunc_CSTATE = 0.0;
}

// Model terminate function
void Filters_terminate(RT_MODEL_Filters_T *const Filters_M)
{
  // (no terminate code required)
  UNUSED_PARAMETER(Filters_M);
}

//
// File trailer for generated code.
//
// [EOF]
//
