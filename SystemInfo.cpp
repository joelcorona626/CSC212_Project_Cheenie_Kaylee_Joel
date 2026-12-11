#include "SystemInfo.hpp"

#include <sstream>
#include <thread>
#include <string>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>   // ShellExecuteA
#include <intrin.h>

// Read the CPU brand string directly via CPUID.
static std::string cpuidBrand() {
    int regs[4] = { 0 };
    char brand[0x40] = { 0 };
    __cpuid(regs, 0x80000000);
    unsigned maxExt = (unsigned)regs[0];
    if (maxExt >= 0x80000004) {
        __cpuid((int*)(brand + 0),  0x80000002);
        __cpuid((int*)(brand + 16), 0x80000003);
        __cpuid((int*)(brand + 32), 0x80000004);
        std::string s(brand);
        size_t start = s.find_first_not_of(' ');
        return (start == std::string::npos) ? s : s.substr(start);
    }
    return "Unknown CPU";
}
#else
#include <cstdlib>      // std::system (non-Windows open)
#endif

SystemInfo querySystemInfo() {
    SystemInfo s;

#ifdef _WIN32
    s.os = "Windows";
    typedef LONG (WINAPI *RtlGetVersionPtr)(PRTL_OSVERSIONINFOW);
    HMODULE ntdll = GetModuleHandleW(L"ntdll.dll");
    if (ntdll) {
        RtlGetVersionPtr p =
            reinterpret_cast<RtlGetVersionPtr>(
                reinterpret_cast<void*>(GetProcAddress(ntdll, "RtlGetVersion")));
        if (p) {
            RTL_OSVERSIONINFOW vi{};
            vi.dwOSVersionInfoSize = sizeof(vi);
            if (p(&vi) == 0) {
                const char* name = (vi.dwBuildNumber >= 22000) ? "Windows 11" : "Windows 10";
                std::ostringstream os;
                os << name << " (build " << vi.dwBuildNumber << ")";
                s.os = os.str();
            }
        }
    }

    s.cpu = cpuidBrand();

    SYSTEM_INFO si{};
    GetSystemInfo(&si);
    s.cores = si.dwNumberOfProcessors;

    MEMORYSTATUSEX mem{};
    mem.dwLength = sizeof(mem);
    if (GlobalMemoryStatusEx(&mem)) {
        double gb = (double)mem.ullTotalPhys / (1024.0 * 1024.0 * 1024.0);
        std::ostringstream os;
        os.precision(1);
        os << std::fixed << gb << " GB";
        s.ram = os.str();
    }
#else
    s.os = "Non-Windows";
    s.cores = std::thread::hardware_concurrency();
#endif

    if (s.cores == 0) s.cores = std::thread::hardware_concurrency();

#if defined(__clang__)
    s.compiler = std::string("Clang ") + __clang_version__;
#elif defined(__GNUC__)
    s.compiler = "GCC " + std::to_string(__GNUC__) + "." +
                 std::to_string(__GNUC_MINOR__) + "." + std::to_string(__GNUC_PATCHLEVEL__);
#elif defined(_MSC_VER)
    s.compiler = "MSVC " + std::to_string(_MSC_VER);
#endif

    return s;
}

// Open a path with the OS default handler. On Windows this uses ShellExecute,
// which launches the user's default browser for an .html report.
bool openFileWithDefaultApp(const std::string& path) {
#ifdef _WIN32
    HINSTANCE r = ShellExecuteA(nullptr, "open", path.c_str(),
                                nullptr, nullptr, SW_SHOWNORMAL);
    // ShellExecute returns a value > 32 on success.
    return reinterpret_cast<INT_PTR>(r) > 32;
#else
    std::string cmd = "xdg-open \"" + path + "\" >/dev/null 2>&1 &";
    return std::system(cmd.c_str()) == 0;
#endif
}
