#include <atomic>
#include <cstdint>
#include <type_traits>
#include <new>

template <typename T>
class TripleBuffer {
    static_assert(
        std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>,
        "TripleBuffer requires trivially copyable T"
    );

public:
    TripleBuffer() noexcept {

        read_index_.store(0, std::memory_order_relaxed);
        write_index_ = 1;
        ready_index_.store(2, std::memory_order_relaxed);
    }

    void write(const T& data) noexcept {
        new (&buffers_[write_index_]) T(data);  

        const uint8_t old_ready = ready_index_.exchange(write_index_, std::memory_order_release);

        write_index_ = old_ready;
    }


    bool readLatest(T& output) noexcept {
        const uint8_t old_read = read_index_.load(std::memory_order_acquire);
        const uint8_t new_read =
            ready_index_.exchange(old_read, std::memory_order_acq_rel);

        if (new_read == old_read) {
            output = buffers_[read_index_];
            return false;
        }

        read_index_.store(new_read, std::memory_order_release);
        output = buffers_[read_index_];
        return true;
    }

    T readLatest() noexcept {
        T output{};
        readLatest(output);
        return output;
    }

    TripleBuffer(const TripleBuffer&) = delete;
    TripleBuffer& operator=(const TripleBuffer&) = delete;

private:

    char buffers_[3 * sizeof(T)]; 

    std::atomic<uint8_t> read_index_;

    std::atomic<uint8_t> write_index_;

    std::atomic<uint8_t> ready_index_;
};