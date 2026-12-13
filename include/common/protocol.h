#pragma once
// ─────────────────────────────────────────────────────────────
// protocol.h — seqlock 无锁读写原语 (从 T1 移植)
//
// 定义 Snapshot<T>: 通用的 seqlock 无锁读写模板。
// Phase 3 的 Slot 用它实现 CmdCache (Snapshot<CmdData>)。
//
// 与 T1 的差异:
//   - T1 的 SharedMemory 布局 (含 mc::JointState / mc::ImuState) 暂不移植,
//     因为 Q1 使用自己的 JointStateCache / IMUStateCache 类型。
//     后续 Phase 5 (线程模型移植) 时会引入 T1 的领域类型。
//   - Snapshot<T> 是通用模板, 不依赖具体类型。
// ─────────────────────────────────────────────────────────────

#include <atomic>
#include <cstdint>

namespace mc {

// ── seqlock 模板（无锁读写，奇数 seq = 写入中）──

template <typename T>
struct Snapshot {
    std::atomic<uint32_t> seq{0};
    T data{};

    void write(const T& src) {
        seq.fetch_add(1, std::memory_order_release);    // → 奇数（写入中）
        data = src;
        seq.fetch_add(1, std::memory_order_release);    // → 偶数（写入完成）
    }

    // 返回 true = 成功读到一致快照，false = 写入进行中需要重试
    // ARM 弱内存模型下，acquire 加载只阻止后续操作上移，不阻止先前操作下移。
    // 必须在 dst=data 与第二次 seq 读取之间加 acquire fence，
    // 防止 data 读取被重排到第二次 seq 之后（x86 TSO 不受影响）。
    bool read(T& dst) const {
        uint32_t s;
        do {
            s = seq.load(std::memory_order_acquire);
            if (s & 1) return false;                    // 写入中，调用方可选择重试
            dst = data;
            std::atomic_thread_fence(std::memory_order_acquire);
        } while (seq.load(std::memory_order_relaxed) != s);
        return true;
    }

    // 自旋版本：保证读到一致快照
    T read_spin() const {
        T dst;
        while (!read(dst)) {}
        return dst;
    }
};

}  // namespace mc
