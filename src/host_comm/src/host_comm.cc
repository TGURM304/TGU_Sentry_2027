#include "host_comm.hpp"

#include <algorithm>
#include <cstring>
#include <map>
#include <mutex>
#include <vector>

namespace host_comm {
    namespace {
        constexpr auto max_payload = detail::max_payload;
        constexpr std::size_t frame_overhead = 8;
        constexpr std::size_t capacity = max_payload + frame_overhead;

        struct slot {
            const std::type_info *type;
            std::vector<std::uint8_t> data;
            bool fresh{};
        };

        std::mutex lock;
        std::map<std::uint16_t, slot> slots;
        counters totals;
        std::vector<std::uint8_t> buffer_;

        void scan(bool expired);

        std::uint16_t u16(const std::uint8_t *p) {
            return p[0] | (static_cast<std::uint16_t>(p[1]) << 8);
        }

        std::uint16_t crc16(std::span<const std::uint8_t> data) {
            std::uint16_t crc = 0xffff;
            for (auto byte: data) {
                crc ^= static_cast<std::uint16_t>(byte) << 8;
                for (int bit = 0; bit < 8; ++bit) {
                    crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
                }
            }
            return crc;
        }
    } // namespace

    bool detail::read(std::uint16_t id, const std::type_info &type, void *out, std::size_t size) {
        std::lock_guard guard(lock);
        auto it = slots.find(id);
        if (it == slots.end()) {
            slots.emplace(id, slot{&type, std::vector<std::uint8_t>(size)});
            return false;
        }
        auto &entry = it->second;
        if (*entry.type != type || entry.data.size() != size) {
            ++totals.registration_failed;
            return false;
        }
        if (!entry.fresh) return false;
        std::memcpy(out, entry.data.data(), size);
        entry.fresh = false;
        return true;
    }

    counters stats() {
        std::lock_guard guard(lock);
        return totals;
    }

    void reset_session() {
        std::lock_guard guard(lock);
        buffer_.clear();
        for (auto &item: slots) item.second.fresh = false;
    }

    void input(bytes bytes) {
        std::lock_guard guard(lock);
        totals.rx_bytes += bytes.size();
        while (!bytes.empty()) {
            auto n = std::min(bytes.size(), capacity - buffer_.size());
            buffer_.insert(buffer_.end(), bytes.begin(), bytes.begin() + n);
            bytes = bytes.subspan(n);
            scan(false);
        }
    }

    void expire_fragment() {
        std::lock_guard guard(lock);
        scan(true);
    }

    namespace {
        void scan(bool expired) {
            std::size_t pos = 0;
            while (pos < buffer_.size()) {
                const auto *p = buffer_.data() + pos;
                const auto left = buffer_.size() - pos;
                if (p[0] != 0xa5 || (left > 1 && p[1] != 0x5a)) {
                    ++pos;
                    continue;
                }
                if (left < 6) {
                    if (!expired) break;
                    ++totals.incomplete;
                    ++pos;
                    continue;
                }
                const auto length = u16(p + 4);
                const auto total = length + frame_overhead;
                if (length > max_payload) {
                    ++totals.bad_length;
                    ++pos;
                    continue;
                }
                if (left < total) {
                    if (!expired) break;
                    ++totals.incomplete;
                    ++pos;
                    continue;
                }
                if (crc16({p + 2, 4u + length}) != u16(p + total - 2)) {
                    ++totals.bad_crc;
                    ++pos;
                    continue;
                }
                const auto it = slots.find(u16(p + 2));
                if (it == slots.end()) {
                    ++totals.unknown_id;
                } else if (it->second.data.size() != length) {
                    ++totals.bad_length;
                } else {
                    auto &entry = it->second;
                    if (entry.fresh) ++totals.overwritten;
                    std::memcpy(entry.data.data(), p + 6, length);
                    entry.fresh = true;
                    ++totals.received;
                }
                pos += total;
            }
            buffer_.erase(buffer_.begin(), buffer_.begin() + pos);
        }
    } // namespace
} // namespace host_comm
