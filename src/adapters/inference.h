#pragma once
#include <string>
#include <vector>
#include <memory>
#include <thread>
#include <mutex>
#include <queue>
#include <atomic>
#include <onnxruntime_cxx_api.h>
#include <condition_variable>
struct NamedTensor {
    std::string       name;
    std::vector<int64_t> shape;
    std::vector<float>   data;
};

class ONNXAsyncSession {
public:
    ONNXAsyncSession(const std::string& model_path);
    ~ONNXAsyncSession();

    // 主线程: 提交输入 (单输入/多输入)
    void infer_async(const float* data, int64_t size);
    void infer_async(const std::vector<NamedTensor>& inputs);

    // Return the newest result only when it is newer than last_generation.
    std::vector<float> get_latest(uint64_t last_generation = 0,
                                  uint64_t* generation = nullptr);

    // 同步推理: 阻塞直到完成, 返回结果 (对标 Python session.run())
    std::vector<float> infer_sync(const std::vector<NamedTensor>& inputs);
    bool ready() const { return _output_ready.load(); }
    void clear_latest();

    int input_count() const { return _input_count; }
    int64_t input_size(int idx=0) const { return idx < (int)_input_sizes.size() ? _input_sizes[idx] : 0; }
    int64_t output_size() const { return _output_size; }
    const std::string& input_name(int idx=0) const { return _input_names[idx]; }

private:
    void _worker();

    Ort::Env                      _env{ORT_LOGGING_LEVEL_WARNING, "onnx_async"};
    std::unique_ptr<Ort::Session> _session;
    Ort::AllocatorWithDefaultOptions _allocator;

    int              _input_count = 0;
    std::vector<std::string> _input_names;
    std::vector<int64_t>     _input_sizes;
    std::vector<std::string> _output_names;
    int64_t          _output_size = 0;

    std::mutex  _queue_mtx;
    std::condition_variable _cv;
    std::queue<std::vector<NamedTensor>> _input_queue;

    std::mutex          _output_mtx;
    std::vector<float>  _latest_output;

    std::mutex          _session_mtx;  // 保护 _session->Run() 不被并发调用

    std::atomic<bool>   _running{true};
    std::atomic<bool>   _output_ready{false};
    std::atomic<uint64_t> _output_generation{0};
    std::thread         _worker_thread;
};
