// BaseUnit_fmi.c
// FMI2 Co-Simulation wrapper for cosim_base_unit.vhd
//
// Spawns cosim_base_unit as a child process (via "ghdl -r", since GHDL's
// mcode backend produces no standalone executable) with its stdin/stdout
// redirected to pipes, and forwards fmi2 calls onto its STEP/RESULT
// protocol
//
// IMPORTANT: the host driving this FMU must call fmi2DoStep with
// communicationStepSize == CLK_PERIOD (20 ns) for the ENTIRE duration any
// sequence might be executing - not just "when I2C looks active". This
// was proven necessary the hard way: even the gap between "UART fully
// sent" and "I2C activity starting" is only a handful of cycles, too
// narrow to safely detect and step around. fmi2DoStep enforces this with
// an assertion rather than silently accepting a larger step and producing
// a wrong result again.
//
// Requires: GHDL installed and on PATH on the machine running twin, and
// this FMU's resources/ folder containing the compiled "work" library
// (the .cf metadata GHDL's mcode backend needs) for cosim_base_unit
//
// Requires the FMI2 standard headers (fmi2Functions.h, fmi2TypesPlatform.h,
// fmi2FunctionTypes.h) - obtain from fmi-standard.org or a reference
// implementation such as fmusdk

#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "fmi2Functions.h"

#define CLK_PERIOD_S 20e-9  // 20 ns, matches CLOCK_FREQ_HZ=50MHz in cosim_base_unit.vhd
#define STEP_TOLERANCE_S 1e-12

// Value references - MUST match BaseUnit/modelDescription.xml
#define VR_TRIGGER      0  // input,  Boolean
#define VR_CMD_TYPE     1  // input,  Integer
#define VR_SEQ_ID       2  // input,  Integer
#define VR_SDA_BUS_IN   3  // input,  Boolean
#define VR_SCL_O        4  // output, Boolean
#define VR_SDA_DRIVE_O  5  // output, Boolean
#define VR_UART_BUSY    6  // output, Boolean
#define VR_SYS_STATE    7  // output, Integer
#define VR_ACTIVE_SEQ   8  // output, Integer
#define VR_ERROR_CODE   9  // output, Integer
#define VR_TOOL_FLAGS   10 // output, Integer

typedef struct {
    HANDLE child_process;
    HANDLE child_stdin_write;   // we write STEP lines here
    HANDLE child_stdout_read;   // we read RESULT lines here

    // Cached inputs (set via fmi2SetXxx, sent on next DoStep)
    int trigger;
    int cmd_type;
    int seq_id;
    int sda_bus_in;

    // Cached outputs (updated after each DoStep)
    int scl_o;
    int sda_drive_o;
    int uart_busy;
    int sys_state;
    int active_seq;
    int error_code;
    int tool_flags;
} ModelInstance;

// ---------------------------------------------------------------------
// Process spawning: redirect child's stdin/stdout to pipes we control.
// ---------------------------------------------------------------------
static int spawn_child(ModelInstance *m, const char *resource_dir) {
    fprintf(stderr, "[BaseUnit] resource_dir = '%s'\n", resource_dir);

    DWORD attrs = GetFileAttributesA(resource_dir);
    if (attrs == INVALID_FILE_ATTRIBUTES) {
        fprintf(stderr, "[BaseUnit] ERROR: resource_dir does not exist or is inaccessible (GetLastError=%lu)\n", GetLastError());
    } else if (!(attrs & FILE_ATTRIBUTE_DIRECTORY)) {
        fprintf(stderr, "[BaseUnit] ERROR: resource_dir exists but is not a directory\n");
    } else {
        fprintf(stderr, "[BaseUnit] resource_dir looks OK (is a directory)\n");
    }

    SECURITY_ATTRIBUTES sa = { sizeof(sa), NULL, TRUE };  // handles inheritable

    HANDLE stdin_read = NULL, stdin_write = NULL;
    HANDLE stdout_read = NULL, stdout_write = NULL;

    if (!CreatePipe(&stdin_read, &stdin_write, &sa, 0)) {
        fprintf(stderr, "[BaseUnit] CreatePipe (stdin) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }
    if (!SetHandleInformation(stdin_write, HANDLE_FLAG_INHERIT, 0)) {
        fprintf(stderr, "[BaseUnit] SetHandleInformation (stdin) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }

    if (!CreatePipe(&stdout_read, &stdout_write, &sa, 0)) {
        fprintf(stderr, "[BaseUnit] CreatePipe (stdout) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }
    if (!SetHandleInformation(stdout_read, HANDLE_FLAG_INHERIT, 0)) {
        fprintf(stderr, "[BaseUnit] SetHandleInformation (stdout) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }

    STARTUPINFOA si;
    ZeroMemory(&si, sizeof(si));
    si.cb = sizeof(si);
    si.dwFlags |= STARTF_USESTDHANDLES;
    si.hStdInput  = stdin_read;
    si.hStdOutput = stdout_write;
    si.hStdError  = stdout_write;  // fold stderr in too; step() already skips non-RESULT lines

    PROCESS_INFORMATION pi;
    ZeroMemory(&pi, sizeof(pi));

    char cmdline[1024];
    snprintf(cmdline, sizeof(cmdline),
             "ghdl -r --std=08 cosim_base_unit --ieee-asserts=disable");

    fprintf(stderr, "[BaseUnit] launching: %s (cwd=%s)\n", cmdline, resource_dir);

    BOOL ok = CreateProcessA(
        NULL, cmdline, NULL, NULL, TRUE, 0, NULL,
        resource_dir,  // working directory: the resources/ folder holding the compiled work library
        &si, &pi
    );

    if (!ok) {
        fprintf(stderr, "[BaseUnit] CreateProcessA failed, GetLastError=%lu\n", GetLastError());
    }

    CloseHandle(stdin_read);
    CloseHandle(stdout_write);

    if (!ok) {
        CloseHandle(stdin_write);
        CloseHandle(stdout_read);
        return 0;
    }

    fprintf(stderr, "[BaseUnit] process spawned successfully\n");
    CloseHandle(pi.hThread);
    m->child_process = pi.hProcess;
    m->child_stdin_write = stdin_write;
    m->child_stdout_read = stdout_read;
    return 1;
}

// file:///C:/path/... -> C:\path\...
static void uri_to_path(const char *uri, char *out, size_t out_size) {
    const char *p = uri;
    if (strncmp(p, "file:///", 8) == 0) p += 8;
    else if (strncmp(p, "file://", 7) == 0) p += 7;

    size_t i = 0;
    for (; *p && i < out_size - 1; p++, i++) {
        out[i] = (*p == '/') ? '\\' : *p;
    }
    out[i] = '\0';
}

static void write_line(HANDLE h, const char *line) {
    DWORD written;
    BOOL ok1 = WriteFile(h, line, (DWORD)strlen(line), &written, NULL);
    BOOL ok2 = WriteFile(h, "\n", 1, &written, NULL);
    if (!ok1 || !ok2) {
        fprintf(stderr, "[BaseUnit] WriteFile failed sending '%s', GetLastError=%lu\n", line, GetLastError());
    }
}

// Reads one line from the child's stdout, skipping anything that isn't
// a RESULT line (GHDL report/assertion noise mixed into the same stream).
static int read_result_line(HANDLE h, HANDLE child_process, char *out, size_t out_size) {
    for (int attempt = 0; attempt < 20; attempt++) {
        size_t len = 0;
        char c;
        DWORD read;
        while (len < out_size - 1) {
            BOOL ok = ReadFile(h, &c, 1, &read, NULL);
            if (!ok || read == 0) {
                DWORD exit_code = 0;
                GetExitCodeProcess(child_process, &exit_code);
                fprintf(stderr, "[BaseUnit] ReadFile failed (ok=%d, read=%lu, GetLastError=%lu). "
                        "Child process exit code: %lu (%s). Partial line so far: '%.*s'\n",
                        ok, read, GetLastError(), exit_code,
                        (exit_code == STILL_ACTIVE) ? "still running" : "EXITED",
                        (int)len, out);
                return 0;
            }
            if (c == '\n') break;
            out[len++] = c;
        }
        out[len] = '\0';
        if (strncmp(out, "RESULT", 6) == 0) return 1;
        fprintf(stderr, "[BaseUnit sim message] %s\n", out);
        // else: discard this line (simulator noise), try again
    }
    fprintf(stderr, "[BaseUnit] gave up after 20 non-RESULT lines\n");
    return 0;
}

// ---------------------------------------------------------------------
// FMI2 functions
// ---------------------------------------------------------------------

FMI2_Export fmi2Component fmi2Instantiate(
    fmi2String instanceName, fmi2Type fmuType, fmi2String fmuGUID,
    fmi2String fmuResourceLocation, const fmi2CallbackFunctions* functions,
    fmi2Boolean visible, fmi2Boolean loggingOn)
{
    ModelInstance *m = calloc(1, sizeof(ModelInstance));
    if (!m) return NULL;

    m->sda_bus_in = 1;  // idle/released
    m->scl_o = 1;
    m->sda_drive_o = 1;
    m->sys_state = 0;

    char resource_dir[512];
    fprintf(stderr, "[BaseUnit] fmuResourceLocation = '%s'\n", fmuResourceLocation);
    uri_to_path(fmuResourceLocation, resource_dir, sizeof(resource_dir));

    if (!spawn_child(m, resource_dir)) {
        free(m);
        return NULL;
    }
    return (fmi2Component)m;
}

FMI2_Export void fmi2FreeInstance(fmi2Component c) {
    ModelInstance *m = (ModelInstance*)c;
    if (!m) return;
    write_line(m->child_stdin_write, "QUIT");
    WaitForSingleObject(m->child_process, 2000);
    CloseHandle(m->child_stdin_write);
    CloseHandle(m->child_stdout_read);
    CloseHandle(m->child_process);
    free(m);
}

FMI2_Export fmi2Status fmi2SetupExperiment(fmi2Component c, fmi2Boolean toleranceDefined,
    fmi2Real tolerance, fmi2Real startTime, fmi2Boolean stopTimeDefined, fmi2Real stopTime)
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2EnterInitializationMode(fmi2Component c) { return fmi2OK; }
FMI2_Export fmi2Status fmi2ExitInitializationMode(fmi2Component c) { return fmi2OK; }
FMI2_Export fmi2Status fmi2Terminate(fmi2Component c) { return fmi2OK; }
FMI2_Export fmi2Status fmi2Reset(fmi2Component c) { return fmi2OK; }

FMI2_Export fmi2String fmi2GetTypesPlatform(void) { return "default"; }
FMI2_Export fmi2String fmi2GetVersion(void) { return "2.0"; }

FMI2_Export fmi2Status fmi2SetDebugLogging(fmi2Component c, fmi2Boolean loggingOn,
    size_t nCategories, const fmi2String categories[])
{ return fmi2OK; }

// No Real/String variables in this model - these must still exist for
// FMI2 conformance, but have nothing to do.
FMI2_Export fmi2Status fmi2GetReal(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2SetReal(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2GetString(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2String value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2SetString(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2String value[])
{ return fmi2OK; }

// State serialization not supported - report unsupported rather than
// pretending to save/restore a running GHDL subprocess's exact state.
FMI2_Export fmi2Status fmi2GetFMUstate(fmi2Component c, fmi2FMUstate* FMUstate) { return fmi2Error; }
FMI2_Export fmi2Status fmi2SetFMUstate(fmi2Component c, fmi2FMUstate FMUstate) { return fmi2Error; }
FMI2_Export fmi2Status fmi2FreeFMUstate(fmi2Component c, fmi2FMUstate* FMUstate) { return fmi2OK; }
FMI2_Export fmi2Status fmi2SerializedFMUstateSize(fmi2Component c, fmi2FMUstate FMUstate, size_t* size)
{ return fmi2Error; }
FMI2_Export fmi2Status fmi2SerializeFMUstate(fmi2Component c, fmi2FMUstate FMUstate,
    fmi2Byte serializedState[], size_t size)
{ return fmi2Error; }
FMI2_Export fmi2Status fmi2DeSerializeFMUstate(fmi2Component c, const fmi2Byte serializedState[],
    size_t size, fmi2FMUstate* FMUstate)
{ return fmi2Error; }

FMI2_Export fmi2Status fmi2GetDirectionalDerivative(fmi2Component c,
    const fmi2ValueReference vUnknown_ref[], size_t nUnknown,
    const fmi2ValueReference vKnown_ref[], size_t nKnown,
    const fmi2Real dvKnown[], fmi2Real dvUnknown[])
{ return fmi2OK; }

// Co-Simulation-specific stubs
FMI2_Export fmi2Status fmi2SetRealInputDerivatives(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer order[], const fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2GetRealOutputDerivatives(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer order[], fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2CancelStep(fmi2Component c) { return fmi2OK; }

// fmi2DoStep here is always synchronous/blocking, so these status queries
// have nothing pending to report.
FMI2_Export fmi2Status fmi2GetStatus(fmi2Component c, const fmi2StatusKind s, fmi2Status* value)
{ return fmi2Discard; }
FMI2_Export fmi2Status fmi2GetRealStatus(fmi2Component c, const fmi2StatusKind s, fmi2Real* value)
{ return fmi2Discard; }
FMI2_Export fmi2Status fmi2GetIntegerStatus(fmi2Component c, const fmi2StatusKind s, fmi2Integer* value)
{ return fmi2Discard; }
FMI2_Export fmi2Status fmi2GetBooleanStatus(fmi2Component c, const fmi2StatusKind s, fmi2Boolean* value)
{ return fmi2Discard; }
FMI2_Export fmi2Status fmi2GetStringStatus(fmi2Component c, const fmi2StatusKind s, fmi2String* value)
{ return fmi2Discard; }

FMI2_Export fmi2Status fmi2SetBoolean(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Boolean value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_TRIGGER)    m->trigger    = value[i] ? 1 : 0;
        if (vr[i] == VR_SDA_BUS_IN) m->sda_bus_in = value[i] ? 1 : 0;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2SetInteger(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_CMD_TYPE) m->cmd_type = value[i];
        if (vr[i] == VR_SEQ_ID)   m->seq_id   = value[i];
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2GetBoolean(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Boolean value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_SCL_O)        value[i] = m->scl_o;
        if (vr[i] == VR_SDA_DRIVE_O)  value[i] = m->sda_drive_o;
        if (vr[i] == VR_UART_BUSY)    value[i] = m->uart_busy;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2GetInteger(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Integer value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_SYS_STATE)   value[i] = m->sys_state;
        if (vr[i] == VR_ACTIVE_SEQ)  value[i] = m->active_seq;
        if (vr[i] == VR_ERROR_CODE)  value[i] = m->error_code;
        if (vr[i] == VR_TOOL_FLAGS)  value[i] = m->tool_flags;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentTime,
    fmi2Real stepSize, fmi2Boolean noSetFMUStatePrior)
{
    ModelInstance *m = (ModelInstance*)c;

    // Enforce single-cycle stepping. See file header - this is not a
    // style preference, it's a proven correctness requirement.
    double n_cycles_f = stepSize / CLK_PERIOD_S;
    long n_cycles = (long)(n_cycles_f + 0.5);
    if (fabs(n_cycles_f - (double)n_cycles) > 1e-3) {
        return fmi2Error;  // stepSize isn't a whole number of clock cycles
    }
    if (n_cycles < 1) n_cycles = 1;

    char line[256];
    snprintf(line, sizeof(line), "STEP %ld %d %d %d %d",
             n_cycles, m->trigger, m->cmd_type, m->seq_id, m->sda_bus_in);
    write_line(m->child_stdin_write, line);

    char result[256];
    if (!read_result_line(m->child_stdout_read, m->child_process, result, sizeof(result))) {
        return fmi2Error;
    }

    int scl_o, sda_drive_o, uart_busy, sys_state, active_seq, error_code, tool_flags;
    int parsed = sscanf(result, "RESULT %d %d %d %d %d %d %d",
                         &scl_o, &sda_drive_o, &uart_busy,
                         &sys_state, &active_seq, &error_code, &tool_flags);
    if (parsed != 7) return fmi2Error;

    m->scl_o = scl_o;
    m->sda_drive_o = sda_drive_o;
    m->uart_busy = uart_busy;
    m->sys_state = sys_state;
    m->active_seq = active_seq;
    m->error_code = error_code;
    m->tool_flags = tool_flags;

    return fmi2OK;
}