// Windows entry point: timer precision, crash logging and hand-over to the game.
#include <windows.h>
#include <timeapi.h>

#include "core/log.hpp"
#include "game/app.hpp"
#include "platform/platform.hpp"

namespace {

LONG WINAPI reportCrash(EXCEPTION_POINTERS* info) {
    // The offset from the module base locates the source line through the PDB.
    const auto base = reinterpret_cast<std::uintptr_t>(GetModuleHandleW(nullptr));
    const auto address = reinterpret_cast<std::uintptr_t>(info->ExceptionRecord->ExceptionAddress);
    kromka::log::error("Crash: code {:#x}, offset {:#x}", info->ExceptionRecord->ExceptionCode, address - base);
    return EXCEPTION_EXECUTE_HANDLER;
}

}  // namespace

int WINAPI wWinMain(_In_ HINSTANCE, _In_opt_ HINSTANCE, _In_ PWSTR, _In_ int) {
    SetUnhandledExceptionFilter(&reportCrash);
    timeBeginPeriod(1);
    const int code = kromka::runGame(kromka::platform::commandLineArguments());
    timeEndPeriod(1);
    return code;
}
