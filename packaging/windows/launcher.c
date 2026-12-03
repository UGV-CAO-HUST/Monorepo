/* Portable launcher: runs runtime\pythonw.exe (or python.exe for CONSOLE build) with app\run.py.
 * Build: x86_64-w64-mingw32-gcc -municode -mwindows launcher.c res.o -o "UGV Ground Station.exe"
 */
#include <windows.h>
#include <wchar.h>

#ifdef CONSOLE
#define PYEXE L"python.exe"
#else
#define PYEXE L"pythonw.exe"
#endif

static const wchar_t *skip_argv0(const wchar_t *cmd) {
    if (*cmd == L'"') {
        cmd++;
        while (*cmd && *cmd != L'"') cmd++;
        if (*cmd) cmd++;
    } else {
        while (*cmd && *cmd != L' ' && *cmd != L'\t') cmd++;
    }
    while (*cmd == L' ' || *cmd == L'\t') cmd++;
    return cmd;
}

int wmain(void) {
    wchar_t dir[MAX_PATH * 2], python[MAX_PATH * 2], script[MAX_PATH * 2];
    DWORD n = GetModuleFileNameW(NULL, dir, MAX_PATH * 2);
    if (!n || n >= MAX_PATH * 2) return 1;
    wchar_t *slash = wcsrchr(dir, L'\\');
    if (slash) *slash = 0;
    _snwprintf(python, MAX_PATH * 2, L"%ls\\runtime\\%ls", dir, PYEXE);
    _snwprintf(script, MAX_PATH * 2, L"%ls\\app\\run.py", dir);
    if (GetFileAttributesW(python) == INVALID_FILE_ATTRIBUTES) {
        MessageBoxW(NULL, L"Khong tim thay thu muc runtime\\ canh file .exe.\n"
                          L"Hay giai nen TOAN BO file zip roi chay lai.\n\n"
                          L"runtime\\ folder not found next to the .exe. Extract the whole zip first.",
                    L"UGV Ground Station", MB_ICONERROR);
        return 1;
    }
    const wchar_t *args = skip_argv0(GetCommandLineW());
    size_t len = wcslen(python) + wcslen(script) + wcslen(args) + 32;
    wchar_t *cmd = HeapAlloc(GetProcessHeap(), 0, len * sizeof(wchar_t));
    /* -E: ignore PYTHON* variables, -s: ignore user site-packages => isolated from any installed Python */
    _snwprintf(cmd, len, L"\"%ls\" -E -s \"%ls\" %ls", python, script, args);

    SetEnvironmentVariableW(L"PYTHONHOME", NULL);
    SetEnvironmentVariableW(L"PYTHONPATH", NULL);
    SetEnvironmentVariableW(L"QT_PLUGIN_PATH", NULL);
    SetEnvironmentVariableW(L"QT_QPA_PLATFORM_PLUGIN_PATH", NULL);
    SetEnvironmentVariableW(L"PYTHONUTF8", L"1");

    STARTUPINFOW si = { sizeof(si) };
    PROCESS_INFORMATION pi;
    if (!CreateProcessW(python, cmd, NULL, NULL, FALSE, 0, NULL, dir, &si, &pi)) {
        MessageBoxW(NULL, L"Khong khoi dong duoc Python runtime. / Could not start the runtime.",
                    L"UGV Ground Station", MB_ICONERROR);
        return 1;
    }
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD code = 0;
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return (int)code;
}
