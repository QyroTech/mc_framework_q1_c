#pragma once
// ─────────────────────────────────────────────────────────────
// sensor_buffer.h — 无锁三缓冲 (从 T1 移植)
// ─────────────────────────────────────────────────────────────
// 单写者（comm 线程），多读者（control / scheduler 线程）。
// 使用 seqlock 保护缓冲区切换，读者自旋重试保证读到一致快照。
// 三缓冲设计：写者永远不会覆盖读者正在使用的缓冲区。
//
// 相比 Q1 旧版 (sensor_double_buffer.h) 的改进:
//   - 写者无锁: 不再需要 write_mtx_，单写者天然互斥
//   - seqlock: 读者通过序列号检测一致性，无需原子引用计数
//   - 值拷贝读取: read() 返回 T 值，避免悬空引用风险
// ─────────────────────────────────────────────────────────────

#include <atomic>
#include <cstdint>
#include <array>

namespace mc {

template <typename T>
class SensorBuffer {
public:
    // ═══ T1 原始 API ═══

    // 写者调用：获取可写的缓冲区（写者独占，无需加锁）
    T& write_buffer() {
        return bufs_[write_idx_];
    }

    // 写者调用：写完后发布，让读者可见
    void publish() {
        seq_.fetch_add(1, std::memory_order_release);   // → 奇数（切换中）
        std::atomic_thread_fence(std::memory_order_release);
        read_idx_ = write_idx_;
        write_idx_ = (write_idx_ + 1) % 3;              // 推进到下一个槽
        seq_.fetch_add(1, std::memory_order_release);   // → 偶数（切换完成）
        has_data_.store(true, std::memory_order_release);
    }

    // 读者调用：自旋直到读到一致快照
    T read() const {
        T result;
        uint32_t s;
        do {
            s = seq_.load(std::memory_order_acquire);
            if (s & 1) continue;                         // 切换中，重试
            std::atomic_thread_fence(std::memory_order_acquire);
            result = bufs_[read_idx_];
        } while (seq_.load(std::memory_order_relaxed) != s);
        return result;
    }

    // 读者调用：尝试读一次，返回 false 表示需要重试
    bool try_read(T& dst) const {
        uint32_t s = seq_.load(std::memory_order_acquire);
        if (s & 1) return false;
        std::atomic_thread_fence(std::memory_order_acquire);
        dst = bufs_[read_idx_];
        return seq_.load(std::memory_order_relaxed) == s;
    }

    // ═══ Q1 兼容 API（迁移期保留，后续 Phase 移除）═══

    // 便捷写入：等价于 write_buffer() + 赋值 + publish()
    // 兼容旧代码的 _buf.write(data) 调用
    void write(const T& data) {
        write_buffer() = data;
        publish();
    }

    // 是否已接收过至少一次数据
    // 兼容旧代码的 if (!buf.has_data()) 检查
    bool has_data() const {
        return has_data_.load(std::memory_order_acquire);
    }

private:
    std::array<T, 3>    bufs_{};
    uint8_t             write_idx_{0};
    uint8_t             read_idx_{1};
    std::atomic<uint32_t> seq_{0};
    std::atomic<bool>   has_data_{false};
};

}  // namespace mc

// ── 向后兼容：将 mc::SensorBuffer 引入全局命名空间 ──
// Q1 旧代码使用 SensorBuffer<JointStateCache> (无命名空间前缀)
// 此 using 声明确保旧代码无需修改即可编译
using mc::SensorBuffer;
