#pragma once
#include <string>

// Plain machine-spec fields filled in by querySystemInfo().
// Kept in its own translation unit so <windows.h> never collides with
// raylib's identifiers (Rectangle, CloseWindow, DrawText, ShowCursor, ...).
struct SystemInfo {
    std::string os        = "Unknown OS";
    std::string cpu       = "Unknown CPU";
    unsigned    cores     = 0;        // logical processors
    std::string ram       = "Unknown";
    std::string compiler  = "Unknown compiler";
    std::string buildDate = __DATE__ " " __TIME__;
};

// Collect OS / CPU / core count / RAM. GPU + GL version are filled in
// separately from the raylib side (they need the live GL context).
SystemInfo querySystemInfo();

// Open a file with the OS default handler (e.g. the HTML report in the
// default browser). Kept here so the Windows ShellExecute call stays out of
// the raylib translation unit. Returns true if the open request succeeded.
bool openFileWithDefaultApp(const std::string& path);
