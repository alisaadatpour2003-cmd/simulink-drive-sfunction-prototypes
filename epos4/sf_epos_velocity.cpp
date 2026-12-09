#define S_FUNCTION_NAME  sf_epos_velocity
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"
#include <windows.h>
#include <string.h>   // strcpy_s, sprintf_s

#include "Definitions.h"

// ======================= User configuration =======================
static const WORD   kNodeIdDefault = 31;     // matches your MATLAB test
static const real_T kTs           = 0.01;    // 10 ms

static const char* kDeviceName    = "EPOS4";
static const char* kProtocolStack = "MAXON SERIAL V2";
static const char* kInterfaceName = "USB";
static const char* kPortName      = "USB0";

// 3 = Profile Velocity Mode (as you used in MATLAB)
static const char kOpModeVelocity = 3;

// Optional: clamp command to a safe range (rpm)
static const long kCmdMinRpm = -2000;
static const long kCmdMaxRpm =  2000;

// ======================= State =======================
static HANDLE gKeyHandle = 0;
static WORD   gNodeId    = kNodeIdDefault;

// Debug counter
static int gDbgCount = 0;

// ======================= Helpers =======================
static long clampLong(long v, long lo, long hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void setErr(SimStruct *S, const char* where, DWORD errorCode)
{
    char msg[256];
    sprintf_s(msg, "EPOS: %s failed. NodeId=%u errorCode=%lu",
              where, (unsigned)gNodeId, (unsigned long)errorCode);
    ssSetErrorStatus(S, msg);
}

// ======================= Simulink API =======================
static void mdlInitializeSizes(SimStruct *S)
{
    ssSetNumSFcnParams(S, 0);

    if (!ssSetNumInputPorts(S, 1)) return;
    ssSetInputPortWidth(S, 0, 1);                // velocity command (rpm)
    ssSetInputPortDirectFeedThrough(S, 0, 1);

    if (!ssSetNumOutputPorts(S, 1)) return;
    ssSetOutputPortWidth(S, 0, 3);               // [status, cmdEcho, actualVel]

    ssSetNumSampleTimes(S, 1);
    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

static void mdlInitializeSampleTimes(SimStruct *S)
{
    ssSetSampleTime(S, 0, kTs);
    ssSetOffsetTime(S, 0, 0.0);
}

#define MDL_START
static void mdlStart(SimStruct *S)
{
    DWORD errorCode = 0;

    char deviceName[32];      strcpy_s(deviceName,      kDeviceName);
    char protocolStack[64];   strcpy_s(protocolStack,   kProtocolStack);
    char interfaceName[16];   strcpy_s(interfaceName,   kInterfaceName);
    char portName[16];        strcpy_s(portName,        kPortName);

    ssPrintf("sf_epos_velocity: Opening device...\n");

    gKeyHandle = VCS_OpenDevice(deviceName, protocolStack, interfaceName, portName, &errorCode);
    if (gKeyHandle == 0 || errorCode != 0) {
        char msg[256];
        sprintf_s(msg, "EPOS: VCS_OpenDevice failed. errorCode=%lu", (unsigned long)errorCode);
        ssSetErrorStatus(S, msg);
        return;
    }

    ssPrintf("sf_epos_velocity: Device opened. NodeId=%u\n", (unsigned)gNodeId);

    // Clear faults (non-fatal)
    errorCode = 0;
    VCS_ClearFault(gKeyHandle, gNodeId, &errorCode);

    // Set velocity mode exactly like your MATLAB test
    errorCode = 0;
    if (!VCS_SetOperationMode(gKeyHandle, gNodeId, kOpModeVelocity, &errorCode)) {
        setErr(S, "VCS_SetOperationMode(3)", errorCode);
        return;
    }

    // Enable
    errorCode = 0;
    if (!VCS_SetEnableState(gKeyHandle, gNodeId, &errorCode)) {
        setErr(S, "VCS_SetEnableState", errorCode);
        return;
    }

    ssPrintf("sf_epos_velocity: Enabled. TEST MOVE 1000 rpm for 2 seconds...\n");

    // ---- TEST MOVE ----
    errorCode = 0;
    VCS_MoveWithVelocity(gKeyHandle, gNodeId, 1000, &errorCode);
    Sleep(2000);
    errorCode = 0;
    VCS_MoveWithVelocity(gKeyHandle, gNodeId, 0, &errorCode);

    ssPrintf("sf_epos_velocity: Test move done. Now waiting for mdlOutputs commands.\n");

    gDbgCount = 0;
}

static void mdlOutputs(SimStruct *S, int_T /*tid*/)
{
    const real_T *u = (const real_T*) ssGetInputPortSignal(S, 0);
    real_T *y = ssGetOutputPortRealSignal(S, 0);

    y[0] = -1.0;  // status
    y[1] = 0.0;   // cmdEcho
    y[2] = 0.0;   // actualVel

    if (gKeyHandle == 0)
        return;

    long cmd_rpm = (long)u[0];
    cmd_rpm = clampLong(cmd_rpm, kCmdMinRpm, kCmdMaxRpm);

    y[1] = (real_T)cmd_rpm;


    DWORD errorCode = 0;
    if (!VCS_MoveWithVelocity(gKeyHandle, gNodeId, 1000, &errorCode))
    {
        setErr(S, "VCS_MoveWithVelocity", errorCode);
        return;
    }

    long actual_rpm = 0;
    DWORD ec2 = 0;
    if (VCS_GetVelocityIs(gKeyHandle, gNodeId, &actual_rpm, &ec2))
    {
        y[0] = 1.0;
        y[2] = (real_T)actual_rpm;
    }
    else
    {
        y[0] = -2.0;
        y[2] = 0.0;
    }
}

static void mdlTerminate(SimStruct *S)
{
    DWORD errorCode = 0;

    if (gKeyHandle != 0)
    {
        VCS_MoveWithVelocity(gKeyHandle, gNodeId, 0, &errorCode);

        errorCode = 0;
        VCS_SetDisableState(gKeyHandle, gNodeId, &errorCode);

        errorCode = 0;
        VCS_CloseDevice(gKeyHandle, &errorCode);

        gKeyHandle = 0;
    }

    ssPrintf("sf_epos_velocity: Device closed.\n");
}

#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
