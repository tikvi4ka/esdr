// ToolController_fmi.c
// FMI2 Co-Simulation wrapper for cosim_tool_controller.vhd
//
// Same structure as BaseUnit_fmi.c - see that file's header comment for
// the process-spawning approach and the single-cycle stepSize requirement,
// which applies here identically

#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "fmi2Functions.h"

#define CLK_PERIOD_S 20e-9  // 20 ns, matches CLOCK_FREQ_HZ=50MHz in cosim_tool_controller.vhd

// Value references - MUST match ToolController/modelDescription.xml
#define VR_SCL_BUS_IN   0  // input,  Boolean
#define VR_SDA_BUS_IN   1  // input,  Boolean
#define VR_DIG_IN       2  // input,  Integer (0-255 bitmask)
#define VR_ADC0         3  // input,  Real
#define VR_ADC1         4  // input,  Real
#define VR_ADC2         5  // input,  Real
#define VR_ADC3         6  // input,  Real
#define VR_SDA_DRIVE_O  7  // output, Boolean
#define VR_DIG_OUT      8  // output, Integer (0-255 bitmask)
#define VR_PWM1_A       9  // output, Boolean
#define VR_PWM1_B       10 // output, Boolean
#define VR_PWM1_C       11 // output, Boolean
#define VR_PWM2_A       12 // output, Boolean
#define VR_PWM2_B       13 // output, Boolean
#define VR_PWM2_C       14 // output, Boolean

typedef struct {
    HANDLE child_process;
    HANDLE child_stdin_write;
    HANDLE child_stdout_read;

    // Cached inputs
    int scl_bus_in;
    int sda_bus_in;
    int dig_in;
    double adc0, adc1, adc2, adc3;

    // Cached outputs
    int sda_drive_o;
    int dig_out;
    int pwm1_a, pwm1_b, pwm1_c;
    int pwm2_a, pwm2_b, pwm2_c;
} ModelInstance;

static int spawn_child(ModelInstance *m, const char *resource_dir) {
    fprintf(stderr, "[ToolController] resource_dir = '%s'\n", resource_dir);

    DWORD attrs = GetFileAttributesA(resource_dir);
    if (attrs == INVALID_FILE_ATTRIBUTES) {
        fprintf(stderr, "[ToolController] ERROR: resource_dir does not exist or is inaccessible (GetLastError=%lu)\n", GetLastError());
    } else if (!(attrs & FILE_ATTRIBUTE_DIRECTORY)) {
        fprintf(stderr, "[ToolController] ERROR: resource_dir exists but is not a directory\n");
    } else {
        fprintf(stderr, "[ToolController] resource_dir looks OK (is a directory)\n");
    }

    SECURITY_ATTRIBUTES sa = { sizeof(sa), NULL, TRUE };

    HANDLE stdin_read = NULL, stdin_write = NULL;
    HANDLE stdout_read = NULL, stdout_write = NULL;

    if (!CreatePipe(&stdin_read, &stdin_write, &sa, 0)) {
        fprintf(stderr, "[ToolController] CreatePipe (stdin) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }
    if (!SetHandleInformation(stdin_write, HANDLE_FLAG_INHERIT, 0)) {
        fprintf(stderr, "[ToolController] SetHandleInformation (stdin) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }

    if (!CreatePipe(&stdout_read, &stdout_write, &sa, 0)) {
        fprintf(stderr, "[ToolController] CreatePipe (stdout) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }
    if (!SetHandleInformation(stdout_read, HANDLE_FLAG_INHERIT, 0)) {
        fprintf(stderr, "[ToolController] SetHandleInformation (stdout) failed, GetLastError=%lu\n", GetLastError());
        return 0;
    }

    STARTUPINFOA si;
    ZeroMemory(&si, sizeof(si));
    si.cb = sizeof(si);
    si.dwFlags |= STARTF_USESTDHANDLES;
    si.hStdInput  = stdin_read;
    si.hStdOutput = stdout_write;
    si.hStdError  = stdout_write;

    PROCESS_INFORMATION pi;
    ZeroMemory(&pi, sizeof(pi));

    char cmdline[1024];
    snprintf(cmdline, sizeof(cmdline),
             "ghdl -r --std=08 cosim_tool_controller --ieee-asserts=disable");

    fprintf(stderr, "[ToolController] launching: %s (cwd=%s)\n", cmdline, resource_dir);

    BOOL ok = CreateProcessA(
        NULL, cmdline, NULL, NULL, TRUE, 0, NULL,
        resource_dir, &si, &pi
    );

    if (!ok) {
        fprintf(stderr, "[ToolController] CreateProcessA failed, GetLastError=%lu\n", GetLastError());
    }

    CloseHandle(stdin_read);
    CloseHandle(stdout_write);

    if (!ok) {
        CloseHandle(stdin_write);
        CloseHandle(stdout_read);
        return 0;
    }

    fprintf(stderr, "[ToolController] process spawned successfully\n");
    CloseHandle(pi.hThread);
    m->child_process = pi.hProcess;
    m->child_stdin_write = stdin_write;
    m->child_stdout_read = stdout_read;
    return 1;
}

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
        fprintf(stderr, "[ToolController] WriteFile failed sending '%s', GetLastError=%lu\n", line, GetLastError());
    }
}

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
                fprintf(stderr, "[ToolController] ReadFile failed (ok=%d, read=%lu, GetLastError=%lu). "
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
        fprintf(stderr, "[ToolController sim message] %s\n", out);
    }
    fprintf(stderr, "[ToolController] gave up after 20 non-RESULT lines\n");
    return 0;
}

FMI2_Export fmi2Component fmi2Instantiate(
    fmi2String instanceName, fmi2Type fmuType, fmi2String fmuGUID,
    fmi2String fmuResourceLocation, const fmi2CallbackFunctions* functions,
    fmi2Boolean visible, fmi2Boolean loggingOn)
{
    ModelInstance *m = calloc(1, sizeof(ModelInstance));
    if (!m) return NULL;

    m->scl_bus_in = 1;
    m->sda_bus_in = 1;
    m->sda_drive_o = 1;

    char resource_dir[512];
    fprintf(stderr, "[ToolController] fmuResourceLocation = '%s'\n", fmuResourceLocation);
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

// No Real outputs and no String variables in this model - these must
// still exist for FMI2 conformance, but have nothing to do
FMI2_Export fmi2Status fmi2GetReal(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2GetString(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2String value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2SetString(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2String value[])
{ return fmi2OK; }

// State serialization not supported - report unsupported rather than
// pretending to save/restore a running GHDL subprocess's exact state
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

// Co-Simulation-specifics
FMI2_Export fmi2Status fmi2SetRealInputDerivatives(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer order[], const fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2GetRealOutputDerivatives(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer order[], fmi2Real value[])
{ return fmi2OK; }

FMI2_Export fmi2Status fmi2CancelStep(fmi2Component c) { return fmi2OK; }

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
        if (vr[i] == VR_SCL_BUS_IN) m->scl_bus_in = value[i] ? 1 : 0;
        if (vr[i] == VR_SDA_BUS_IN) m->sda_bus_in = value[i] ? 1 : 0;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2SetInteger(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Integer value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_DIG_IN) m->dig_in = value[i];
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2SetReal(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, const fmi2Real value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_ADC0) m->adc0 = value[i];
        if (vr[i] == VR_ADC1) m->adc1 = value[i];
        if (vr[i] == VR_ADC2) m->adc2 = value[i];
        if (vr[i] == VR_ADC3) m->adc3 = value[i];
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2GetBoolean(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Boolean value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_SDA_DRIVE_O) value[i] = m->sda_drive_o;
        if (vr[i] == VR_PWM1_A)      value[i] = m->pwm1_a;
        if (vr[i] == VR_PWM1_B)      value[i] = m->pwm1_b;
        if (vr[i] == VR_PWM1_C)      value[i] = m->pwm1_c;
        if (vr[i] == VR_PWM2_A)      value[i] = m->pwm2_a;
        if (vr[i] == VR_PWM2_B)      value[i] = m->pwm2_b;
        if (vr[i] == VR_PWM2_C)      value[i] = m->pwm2_c;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2GetInteger(fmi2Component c, const fmi2ValueReference vr[],
    size_t nvr, fmi2Integer value[])
{
    ModelInstance *m = (ModelInstance*)c;
    for (size_t i = 0; i < nvr; i++) {
        if (vr[i] == VR_DIG_OUT) value[i] = m->dig_out;
    }
    return fmi2OK;
}

FMI2_Export fmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentTime,
    fmi2Real stepSize, fmi2Boolean noSetFMUStatePrior)
{
    ModelInstance *m = (ModelInstance*)c;

    double n_cycles_f = stepSize / CLK_PERIOD_S;
    long n_cycles = (long)(n_cycles_f + 0.5);
    if (fabs(n_cycles_f - (double)n_cycles) > 1e-3) {
        return fmi2Error;  // stepSize isn't a whole number of clock cycles
    }
    if (n_cycles < 1) n_cycles = 1;

    char line[256];
    snprintf(line, sizeof(line), "STEP %ld %d %d %d %.6f %.6f %.6f %.6f",
             n_cycles, m->scl_bus_in, m->sda_bus_in, m->dig_in,
             m->adc0, m->adc1, m->adc2, m->adc3);
    write_line(m->child_stdin_write, line);

    char result[256];
    if (!read_result_line(m->child_stdout_read, m->child_process, result, sizeof(result))) {
        return fmi2Error;
    }

    int sda_drive_o, dig_out, pwm1_a, pwm1_b, pwm1_c, pwm2_a, pwm2_b, pwm2_c;
    int parsed = sscanf(result, "RESULT %d %d %d %d %d %d %d %d",
                         &sda_drive_o, &dig_out,
                         &pwm1_a, &pwm1_b, &pwm1_c,
                         &pwm2_a, &pwm2_b, &pwm2_c);
    if (parsed != 8) return fmi2Error;

    m->sda_drive_o = sda_drive_o;
    m->dig_out = dig_out;
    m->pwm1_a = pwm1_a; m->pwm1_b = pwm1_b; m->pwm1_c = pwm1_c;
    m->pwm2_a = pwm2_a; m->pwm2_b = pwm2_b; m->pwm2_c = pwm2_c;

    return fmi2OK;
}