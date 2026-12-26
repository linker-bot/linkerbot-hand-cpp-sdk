#pragma once

#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>

namespace linkerbot::hand::runtime {
    // The owning scheduler serializes access, tracks capacity and publishes
    // receipts. Both native and bound devices use the same ordering rule.
    template <typename Family, typename Job> struct CommandQueue {
        std::deque<Job> fifo;
        std::map<Family, Job> latest;

        [[nodiscard]] std::size_t size() const noexcept { return fifo.size() + latest.size(); }

        // Only continuous commands can replace another pending command.
        std::optional<Job> push(Family family, bool replace, Job job) {
            if (!replace) {
                fifo.push_back(std::move(job));
                return {};
            }
            const auto position = latest.lower_bound(family);
            if (position != latest.end() && !latest.key_comp()(family, position->first)) {
                return std::exchange(position->second, std::move(job));
            }
            latest.emplace_hint(position, std::move(family), std::move(job));
            return {};
        }

        Job pop() {
            auto chosen = latest.end();
            for (auto it = latest.begin(); it != latest.end(); ++it) {
                if (chosen == latest.end() || it->second.sequence() < chosen->second.sequence()) {
                    chosen = it;
                }
            }
            if (chosen != latest.end() && (fifo.empty() || chosen->second.sequence() < fifo.front().sequence())) {
                auto item = std::move(chosen->second);
                latest.erase(chosen);
                return item;
            }
            if (fifo.empty()) {
                throw std::out_of_range("empty command queue");
            }
            auto item = std::move(fifo.front());
            fifo.pop_front();
            return item;
        }
    };
} // namespace linkerbot::hand::runtime
