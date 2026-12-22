// Share of a graphics card that other programs use, from the performance counters "GPU Engine" of Windows.
#include <windows.h>
#include <pdh.h>
#include <pdhmsg.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "platform/platform.hpp"

namespace kromka::platform {

struct OtherGpuLoad::Impl {
    explicit Impl(std::uint64_t luid) : adapter(luid), worker([this](const std::stop_token& stop) { measure(stop); }) {}

    static constexpr std::chrono::seconds kInterval{5};  // rare enough not to show in the frame times

    // Opening the counters takes a while, so all of it happens on this thread and never in a frame.
    void measure(const std::stop_token& stop) {
        PDH_HQUERY query{};
        PDH_HCOUNTER counter{};
        if (PdhOpenQueryW(nullptr, 0, &query) != ERROR_SUCCESS) return;
        if (PdhAddEnglishCounterW(query, L"\\GPU Engine(*)\\Utilization Percentage", 0, &counter) == ERROR_SUCCESS && PdhCollectQueryData(query) == ERROR_SUCCESS) {
            std::unique_lock lock(mutex);
            while (!wake.wait_for(lock, stop, kInterval, [&] { return stop.stop_requested(); })) {
                lock.unlock();
                const auto percent = PdhCollectQueryData(query) == ERROR_SUCCESS ? othersIn(counter) : std::nullopt;
                lock.lock();
                if (!percent) continue;
                sum += *percent;
                highest = std::max(highest, *percent);
                ++samples;
            }
        }
        PdhCloseQuery(query);
    }

    // The counter lists every engine of every process, for example pid_4711_luid_0x00000000_0x00015B4A_phys_0_eng_0_engtype_3D.
    // The game itself has to be among them, otherwise the numbers cannot be trusted.
    std::optional<double> othersIn(PDH_HCOUNTER counter) const {
        DWORD size = 0, count = 0;
        if (PdhGetFormattedCounterArrayW(counter, PDH_FMT_DOUBLE, &size, &count, nullptr) != PDH_STATUS(PDH_MORE_DATA)) return std::nullopt;
        std::vector<std::byte> memory(size);
        const auto items = reinterpret_cast<PDH_FMT_COUNTERVALUE_ITEM_W*>(memory.data());
        if (PdhGetFormattedCounterArrayW(counter, PDH_FMT_DOUBLE, &size, &count, items) != ERROR_SUCCESS) return std::nullopt;
        double own = 0, others = 0;
        for (const PDH_FMT_COUNTERVALUE_ITEM_W& item : std::span(items, count)) {
            unsigned long process = 0, high = 0, low = 0;
            if (item.FmtValue.CStatus != PDH_CSTATUS_VALID_DATA && item.FmtValue.CStatus != PDH_CSTATUS_NEW_DATA) continue;
            if (swscanf_s(item.szName, L"pid_%lu_luid_0x%lx_0x%lx_", &process, &high, &low) != 3 || (std::uint64_t(high) << 32 | low) != adapter) continue;
            const std::wstring_view name = item.szName;
            if (name.contains(L"engtype_3D") || name.contains(L"engtype_Compute") || name.contains(L"engtype_Cuda")) (process == GetCurrentProcessId() ? own : others) += item.FmtValue.doubleValue;
        }
        return own > 0 ? std::optional(std::min(others, 100.0)) : std::nullopt;
    }

    const std::uint64_t adapter;
    std::mutex mutex;
    std::condition_variable_any wake;
    double sum{}, highest{};
    int samples{};
    std::jthread worker;  // the last member: it ends before the others go
};

OtherGpuLoad::OtherGpuLoad(std::uint64_t adapter) : impl_(std::make_unique<Impl>(adapter)) {}
OtherGpuLoad::~OtherGpuLoad() = default;

void OtherGpuLoad::restart() {
    const std::scoped_lock lock(impl_->mutex);
    impl_->sum = impl_->highest = 0;
    impl_->samples = 0;
}

std::optional<OtherGpuLoad::Share> OtherGpuLoad::share() const {
    const std::scoped_lock lock(impl_->mutex);
    if (impl_->samples == 0) return std::nullopt;
    return Share{impl_->sum / impl_->samples, impl_->highest};
}

}  // namespace kromka::platform
