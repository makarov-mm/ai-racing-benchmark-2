// Parallel loop for world generation. The execution order does not affect the result.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <thread>
#include <vector>

namespace kromka {

template <class Body>
void parallelFor(std::size_t count, Body&& body, std::size_t grain = 1) {
    const std::size_t workers = std::min<std::size_t>(std::max(1u, std::thread::hardware_concurrency()), (count + grain - 1) / grain);
    if (workers <= 1) {
        for (std::size_t i = 0; i < count; ++i) body(i);
        return;
    }
    std::atomic<std::size_t> next{0};
    std::vector<std::jthread> threads;
    threads.reserve(workers);
    for (std::size_t w = 0; w < workers; ++w)
        threads.emplace_back([&] {
            for (std::size_t first = next.fetch_add(grain); first < count; first = next.fetch_add(grain))
                for (std::size_t i = first; i < std::min(first + grain, count); ++i) body(i);
        });
}

}  // namespace kromka
