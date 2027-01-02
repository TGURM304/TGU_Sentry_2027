#include "host_comm.hpp"

#include <algorithm>
#include <cstring>

namespace host_comm {
    namespace {
        std::uint16_t u16(const std::uint8_t *p) {
            return p[0] | (static_cast<std::uint16_t>(p[1]) << 8);
        }

        std::uint16_t crc16(Bytes data) {
            std::uint16_t crc = 0xffff;
            for (auto byte: data) {
                crc ^= static_cast<std::uint16_t>(byte) << 8;
                for (int bit = 0; bit < 8; ++bit)
                    crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
            }
            return crc;
        }
    } // namespace

    bool Receiver::read(std::uint16_t id, void *out, std::size_t size) {
        auto [it, inserted] = slots_.try_emplace(id, size);
        if (inserted) return false;
        auto &entry = it->second;
        if (entry.dispatch || entry.data.size() != size) {
            ++counters_.registration_failed;
            return false;
        }
        if (!entry.fresh) return false;
        std::memcpy(out, entry.data.data(), size);
        entry.fresh = false;
        return true;
    }

    void Receiver::reset_session() {
        buffer_.clear();
        for (auto &item: slots_) item.second.fresh = false;
    }

    void Receiver::input(Bytes data) {
        counters_.rx_bytes += data.size();
        while (!data.empty()) {
            const auto count = std::min(data.size(), max_payload + frame_overhead - buffer_.size());
            buffer_.insert(buffer_.end(), data.begin(), data.begin() + count);
            data = data.subspan(count);
            scan(false);
        }
    }

    void Receiver::expire_fragment() {
        scan(true);
    }

    void Receiver::scan(bool expired) {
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
                ++counters_.incomplete;
                ++pos;
                continue;
            }
            const auto length = u16(p + 4);
            const auto total = length + frame_overhead;
            if (length > max_payload) {
                ++counters_.bad_length;
                ++pos;
                continue;
            }
            if (left < total) {
                if (!expired) break;
                ++counters_.incomplete;
                ++pos;
                continue;
            }
            if (crc16({p + 2, 4u + length}) != u16(p + total - 2)) {
                ++counters_.bad_crc;
                ++pos;
                continue;
            }
            const auto it = slots_.find(u16(p + 2));
            if (it == slots_.end()) {
                ++counters_.unknown_id;
            } else if (it->second.data.size() != length) {
                ++counters_.bad_length;
            } else {
                auto &entry = it->second;
                ++counters_.received;
                if (entry.dispatch) {
                    entry.dispatch(p + 6);
                } else {
                    if (entry.fresh) ++counters_.overwritten;
                    std::memcpy(entry.data.data(), p + 6, length);
                    entry.fresh = true;
                }
            }
            pos += total;
        }
        buffer_.erase(buffer_.begin(), buffer_.begin() + pos);
    }

    std::size_t Receiver::encode(std::uint16_t id, Bytes payload,
                                 std::array<std::uint8_t, max_payload + frame_overhead> &frame) {
        if (id < 0x200 || id > 0x2ff || payload.size() > max_payload) return 0;
        frame[0] = 0xa5;
        frame[1] = 0x5a;
        frame[2] = static_cast<std::uint8_t>(id);
        frame[3] = static_cast<std::uint8_t>(id >> 8);
        frame[4] = static_cast<std::uint8_t>(payload.size());
        frame[5] = static_cast<std::uint8_t>(payload.size() >> 8);
        std::copy(payload.begin(), payload.end(), frame.begin() + 6);
        const auto crc = crc16({frame.data() + 2, payload.size() + 4});
        frame[payload.size() + 6] = static_cast<std::uint8_t>(crc);
        frame[payload.size() + 7] = static_cast<std::uint8_t>(crc >> 8);
        return payload.size() + frame_overhead;
    }

    void Receiver::record_tx(std::size_t frame_size, bool sent) {
        if (sent) {
            ++counters_.tx_frames;
            counters_.tx_bytes += frame_size;
        } else {
            ++counters_.tx_failed;
        }
    }
} // namespace host_comm
