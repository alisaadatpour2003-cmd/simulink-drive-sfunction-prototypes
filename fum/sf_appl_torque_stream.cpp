#define S_FUNCTION_NAME  sf_appl_torque_stream
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"
#include "APPL.h"

#include <windows.h>
#include <cstdint>
#include <cstring>
#include <cstdio>

// ===================== USER SETTINGS =====================
static const int    kComNum   = 4;          // COM4
static const DWORD  kBaud     = 115200;     // baud
static const real_T kTs       = 0.001;       // sample time (s)

// If your board resets on open, keep this ON.
// If DTR reset causes trouble, set to 0.
static const int    kDoDtrReset = 1;

// Fixed boot delay after opening/resetting (ms)
// Increase if your MCU boots slower.
static const DWORD  kBootDelayMs = 1200;

// Extra "settle" delay before sending mode (ms)
// This is the key to removing the intermittent mode-set failure.
static const DWORD  kPreModeDelayMs = 250;
// =========================================================

// ---------------- APPL ADDRESS (from your MCU) ----------------
#define Command_Address           0
#define Stream_List_Address       4
#define EXE_SetPoint_Address      64
#define EXE_Mode_Address          69
#define Stream1_Address           72
#define Stream2_Address           73
#define Stream3_Address           74
#define Stream4_Address           75

// ---------------- Control Modes ----------------
#define Torque_Control_Mode       1

// ---------------- Commands ----------------
#define Clear_Fault_Command       1
#define Start_Stream_Command      5
#define Stop_Stream_Command       6
#define Start_Control_Command     7
#define Stop_Control_Command      8

// ---------------- Stream IDs ----------------
#define Torque_Stream             1
#define Speed_Stream              2
#define Position_Stream           3
#define Analog_Input2_Stream      23

// ---------------- APPL globals (defined in APPL.cpp) ----------------
extern uint8_t  APPL_RX_BUFFER[APPL_RX_BUFFER_SIZE];
extern int32_t  APPL_RX_IN_POINTER;
extern int32_t  APPL_RX_OUT_POINTER;
extern uint8_t  APPL_RX_BUF_ERROR;

extern uint8_t  APPL_TX_BUFFER[APPL_TX_BUFFER_SIZE];
extern int32_t  APPL_TX_SIZE;

// ---------------- Local state ----------------
static HANDLE gCom = INVALID_HANDLE_VALUE;
static int    gInitOk = 0;

static volatile float gTorque  = 0.0f;
static volatile float gSpeed   = 0.0f;
static volatile float gPos     = 0.0f;
static volatile float gAIN2    = 0.0f;

static volatile uint8_t gTorqueValid = 0;
static volatile uint8_t gSpeedValid  = 0;
static volatile uint8_t gPosValid    = 0;
static volatile uint8_t gAIN2Valid   = 0;

// ===================== Helpers =====================
static void ResetApplRxState()
{
    APPL_RX_IN_POINTER = 0;
    APPL_RX_OUT_POINTER = 0;
    APPL_RX_BUF_ERROR = APPL_OK;
    std::memset(APPL_RX_BUFFER, 0, APPL_RX_BUFFER_SIZE);
}

static void ResetApplTxState()
{
    APPL_TX_SIZE = 0;
    std::memset(APPL_TX_BUFFER, 0, APPL_TX_BUFFER_SIZE);
}

static HANDLE OpenComHandle(int comNum)
{
    char comPath[32];
    // Use _snprintf for MSVC compatibility
    _snprintf(comPath, sizeof(comPath), "\\\\.\\COM%d", comNum);

    return CreateFileA(
        comPath,
        GENERIC_READ | GENERIC_WRITE,
        0,
        nullptr,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        nullptr
    );
}

static bool ConfigureCom(HANDLE hCom, DWORD baudRate)
{
    if (hCom == INVALID_HANDLE_VALUE) return false;

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(hCom, &dcb)) return false;

    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary  = TRUE;

    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;

    if (!SetCommState(hCom, &dcb)) return false;

    SetupComm(hCom, 4096, 4096);
    PurgeComm(hCom, PURGE_RXCLEAR | PURGE_TXCLEAR);

    COMMTIMEOUTS t{};
    t.ReadIntervalTimeout         = 5;
    t.ReadTotalTimeoutConstant    = 5;
    t.ReadTotalTimeoutMultiplier  = 1;
    t.WriteTotalTimeoutConstant   = 10;
    t.WriteTotalTimeoutMultiplier = 1;

    if (!SetCommTimeouts(hCom, &t)) return false;

    return true;
}

static void HardPurgeAndDrain(HANDLE hCom, DWORD drainMs)
{
    // Purge driver queues
    PurgeComm(hCom, PURGE_RXCLEAR | PURGE_TXCLEAR);

    // Drain anything already queued (boot spam)
    DWORD start = GetTickCount();
    while ((GetTickCount() - start) < drainMs)
    {
        DWORD errors = 0;
        COMSTAT st{};
        if (!ClearCommError(hCom, &errors, &st)) break;
        if (st.cbInQue == 0) break;

        uint8_t tmp[512];
        DWORD toRead = st.cbInQue;
        if (toRead > sizeof(tmp)) toRead = sizeof(tmp);

        DWORD bytesRead = 0;
        if (!ReadFile(hCom, tmp, toRead, &bytesRead, nullptr)) break;
        if (bytesRead == 0) break;
        // discard
        Sleep(2);
    }

    PurgeComm(hCom, PURGE_RXCLEAR | PURGE_TXCLEAR);
}

static void OptionalDtrResetAndBootDelay(HANDLE hCom)
{
    if (kDoDtrReset)
    {
        EscapeCommFunction(hCom, CLRDTR);
        Sleep(80);
        EscapeCommFunction(hCom, SETDTR);
    }
    Sleep(kBootDelayMs);

    // After boot, purge and drain deterministically
    HardPurgeAndDrain(hCom, 200);
}

static bool WriteAll(HANDLE hCom, const uint8_t* data, DWORD len)
{
    DWORD total = 0;
    while (total < len)
    {
        DWORD written = 0;
        if (!WriteFile(hCom, data + total, len - total, &written, nullptr))
            return false;
        if (written == 0)
            return false;
        total += written;
    }
    return true;
}

static bool TransmitApplTxBuffer(HANDLE hCom)
{
    if (APPL_TX_SIZE <= 0) return true;
    bool ok = WriteAll(hCom, APPL_TX_BUFFER, (DWORD)APPL_TX_SIZE);
    APPL_TX_SIZE = 0;
    return ok;
}

static bool SendPacket(HANDLE hCom, uint8_t address, const uint8_t payload6[6], DWORD postDelayMs)
{
    ResetApplTxState();

    uint8_t p[6];
    std::memcpy(p, payload6, 6);

    if (APPL_ADD_PACKET(address, p) != APPL_OK) return false;
    if (!TransmitApplTxBuffer(hCom)) return false;

    if (postDelayMs) Sleep(postDelayMs);
    return true;
}

static void ReceiveAndParse(HANDLE hCom)
{
    // prevent APPL RX wrap edge cases
    if (APPL_RX_IN_POINTER > (APPL_RX_BUFFER_SIZE - 1024))
        ResetApplRxState();

    for (;;)
    {
        DWORD errors = 0;
        COMSTAT st{};
        if (!ClearCommError(hCom, &errors, &st)) return;

        DWORD toRead = st.cbInQue;
        if (toRead == 0) return;

        uint8_t buf[512];
        if (toRead > sizeof(buf)) toRead = sizeof(buf);

        DWORD bytesRead = 0;
        if (!ReadFile(hCom, buf, toRead, &bytesRead, nullptr)) return;
        if (bytesRead == 0) return;

        APPL_MEM_CPY(buf, bytesRead);
        APPL_SCAN();
    }
}

// ===================== REQUIRED CALLBACK =====================
extern "C" void APPL_RECEIVE_CALLBACK(uint8_t rx_address, uint8_t rx_data[6])
{
    float f = 0.0f;
    std::memcpy(&f, rx_data, sizeof(float));

    if (rx_address == Stream1_Address) { gTorque = f; gTorqueValid = 1; }
    else if (rx_address == Stream2_Address) { gSpeed = f; gSpeedValid = 1; }
    else if (rx_address == Stream3_Address) { gPos = f; gPosValid = 1; }
    else if (rx_address == Stream4_Address) { gAIN2 = f; gAIN2Valid = 1; }
}

// ===================== Simulink API =====================
static void mdlInitializeSizes(SimStruct* S)
{
    ssSetNumSFcnParams(S, 0);

    if (!ssSetNumInputPorts(S, 1)) return;
    ssSetInputPortWidth(S, 0, 1);
    ssSetInputPortDataType(S, 0, SS_DOUBLE);
    ssSetInputPortDirectFeedThrough(S, 0, 1);

    // ++++++ این خط را اضافه کنید ++++++
    ssSetInputPortRequiredContiguous(S, 0, 1);

    if (!ssSetNumOutputPorts(S, 1)) return;
    // y = [status, torque, speed, position, ain2]
    ssSetOutputPortWidth(S, 0, 5);

    ssSetNumSampleTimes(S, 1);
    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

static void mdlInitializeSampleTimes(SimStruct* S)
{
    ssSetSampleTime(S, 0, kTs);
    ssSetOffsetTime(S, 0, 0.0);
}

#define MDL_START
static void mdlStart(SimStruct* S)
{
    gInitOk = 0;
    gTorqueValid = gSpeedValid = gPosValid = gAIN2Valid = 0;

    ssPrintf("sf_appl_torque_stream: opening COM%d (baud=%lu)\n", kComNum, (unsigned long)kBaud);

    // Ensure nothing else holds it
    CloseAllHandles(kComNum);

    gCom = OpenComHandle(kComNum);
    if (gCom == INVALID_HANDLE_VALUE)
    {
        ssSetErrorStatus(S, "sf_appl_torque_stream: Cannot open COM handle (CreateFile failed).");
        return;
    }

    if (!ConfigureCom(gCom, kBaud))
    {
        CloseHandle(gCom);
        gCom = INVALID_HANDLE_VALUE;
        ssSetErrorStatus(S, "sf_appl_torque_stream: Cannot configure COM (baud/8N1).");
        return;
    }

    OptionalDtrResetAndBootDelay(gCom);

    // Reset APPL buffers AFTER we cleaned the driver queues
    ResetApplRxState();
    ResetApplTxState();

    // Drain any last bytes so the first APPL parse starts clean
    HardPurgeAndDrain(gCom, 150);

    // 1) Stop anything already running (idempotent)
    { uint8_t p[6] = { Stop_Control_Command,0,0,0,0,0 }; SendPacket(gCom, Command_Address, p, 120); }
    { uint8_t p[6] = { Stop_Stream_Command,0,0,0,0,0 };  SendPacket(gCom, Command_Address, p, 120); }

    // 2) Clear faults
    { uint8_t p[6] = { Clear_Fault_Command,0,0,0,0,0 };  SendPacket(gCom, Command_Address, p, 200); }

    // Fixed settle time before mode set (prevents intermittent failure)
    Sleep(kPreModeDelayMs);

    // 3) Set torque mode
    {
        uint8_t p[6] = {0,0,0,0,0,0};
        uint32_t mode = (uint32_t)Torque_Control_Mode;
        std::memcpy(p, &mode, sizeof(mode));

        if (!SendPacket(gCom, EXE_Mode_Address, p, 200))
        {
            ssSetErrorStatus(S, "sf_appl_torque_stream: Failed to set torque mode.");
            return;
        }
    }

    // 4) Configure stream list: Torque, Speed, Position, AIN2
    {
        uint8_t p[6] = { Torque_Stream, Speed_Stream, Position_Stream, Analog_Input2_Stream, 0, 0 };
        if (!SendPacket(gCom, Stream_List_Address, p, 200))
        {
            ssSetErrorStatus(S, "sf_appl_torque_stream: Failed to write stream list.");
            return;
        }
    }

    // 5) Start streaming
    {
        uint8_t p[6] = { Start_Stream_Command,0,0,0,0,0 };
        if (!SendPacket(gCom, Command_Address, p, 200))
        {
            ssSetErrorStatus(S, "sf_appl_torque_stream: Failed to start stream.");
            return;
        }
    }

    // 6) Start control
    {
        uint8_t p[6] = { Start_Control_Command,0,0,0,0,0 };
        if (!SendPacket(gCom, Command_Address, p, 200))
        {
            ssSetErrorStatus(S, "sf_appl_torque_stream: Failed to start control.");
            return;
        }
    }

    // One final drain/read so the first sim step has data quickly
    ReceiveAndParse(gCom);

    gInitOk = 1;
    ssPrintf("sf_appl_torque_stream: READY (torque mode + streaming active)\n");
}

static void mdlOutputs(SimStruct* S, int_T /*tid*/)
{
    const real_T* u = (const real_T*)ssGetInputPortSignal(S, 0);
    real_T* y = ssGetOutputPortRealSignal(S, 0);

    // y = [status, torque, speed, position, ain2]
    y[0] = 0.0;
    y[1] = (real_T)gTorque;
    y[2] = (real_T)gSpeed;
    y[3] = (real_T)gPos;
    y[4] = (real_T)gAIN2;

    if (!gInitOk || gCom == INVALID_HANDLE_VALUE)
        return;

    // 1) Send torque setpoint FROM INPUT
    float torqueSet = (float)u[0];
    uint8_t p[6] = {0,0,0,0,0,0};
    std::memcpy(p, &torqueSet, sizeof(float));

    if (!SendPacket(gCom, EXE_SetPoint_Address, p, 0))
    {
        ssSetErrorStatus(S, "sf_appl_torque_stream: Failed to send torque setpoint.");
        return;
    }

    // 2) Receive/parse stream packets
    ReceiveAndParse(gCom);

    if (gTorqueValid || gSpeedValid || gPosValid || gAIN2Valid)
        y[0] = 1.0;

    y[1] = (real_T)gTorque;
    y[2] = (real_T)gSpeed;
    y[3] = (real_T)gPos;
    y[4] = (real_T)gAIN2;
}

static void mdlTerminate(SimStruct* S)
{
    if (gCom != INVALID_HANDLE_VALUE)
    {
        // Stop control + stop stream (give it time to transmit)
        { uint8_t p[6] = { Stop_Control_Command,0,0,0,0,0 }; SendPacket(gCom, Command_Address, p, 150); }
        { uint8_t p[6] = { Stop_Stream_Command,0,0,0,0,0 };  SendPacket(gCom, Command_Address, p, 150); }

        FlushFileBuffers(gCom);
        PurgeComm(gCom, PURGE_RXCLEAR | PURGE_TXCLEAR);

        CloseHandle(gCom);
        gCom = INVALID_HANDLE_VALUE;
    }

    gInitOk = 0;
    ssPrintf("sf_appl_torque_stream: COM closed.\n");
}

#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
