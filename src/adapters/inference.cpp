#include "inference.h"
#include <chrono>
#include <spdlog/spdlog.h>

ONNXAsyncSession::ONNXAsyncSession(const std::string& model_path) {
    auto _t0 = std::chrono::steady_clock::now();

    Ort::SessionOptions opts;
    opts.SetIntraOpNumThreads(1);
    opts.SetInterOpNumThreads(1);
    opts.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

    auto _t1 = std::chrono::steady_clock::now();
    _session = std::make_unique<Ort::Session>(_env, model_path.c_str(), opts);
    auto _t2 = std::chrono::steady_clock::now();

    // 读所有 input
    _input_count = _session->GetInputCount();
    for (int i = 0; i < _input_count; ++i) {
        auto name_alloc = _session->GetInputNameAllocated(i, _allocator);
        _input_names.push_back(name_alloc.get());
        auto info = _session->GetInputTypeInfo(i);
        auto shape = info.GetTensorTypeAndShapeInfo().GetShape();
        int64_t sz = 1;
        for (auto d : shape) if (d > 0) sz *= d;
        _input_sizes.push_back(sz);
    }

    // 读所有 output
    size_t n_out = _session->GetOutputCount();
    for (size_t i = 0; i < n_out; ++i) {
        auto name_alloc = _session->GetOutputNameAllocated(i, _allocator);
        _output_names.push_back(name_alloc.get());
        auto info = _session->GetOutputTypeInfo(i);
        auto shape = info.GetTensorTypeAndShapeInfo().GetShape();
        int64_t sz = 1;
        for (auto d : shape) if (d > 0) sz *= d;
        if (i == 0) _output_size = sz;
    }

    auto _t3 = std::chrono::steady_clock::now();
    _worker_thread = std::thread(&ONNXAsyncSession::_worker, this);
    auto _t4 = std::chrono::steady_clock::now();

    double ms_opts   = std::chrono::duration<double, std::milli>(_t1 - _t0).count();
    double ms_load   = std::chrono::duration<double, std::milli>(_t2 - _t1).count();
    double ms_meta   = std::chrono::duration<double, std::milli>(_t3 - _t2).count();
    double ms_thread = std::chrono::duration<double, std::milli>(_t4 - _t3).count();
    double ms_total  = std::chrono::duration<double, std::milli>(_t4 - _t0).count();

    std::string shapes;
    for (int i = 0; i < _input_count; ++i) {
        shapes += "  in" + std::to_string(i) + "=" + std::to_string(_input_sizes[i]) + "(" + _input_names[i] + ")";
    }
    spdlog::info("[ONNX] model loaded: inputs={} out={}", _input_count, _output_size);
    spdlog::info("[ONNX] TIMING: opts={}ms  load={}ms  meta={}ms  thread={}ms  TOTAL={}ms",
              ms_opts, ms_load, ms_meta, ms_thread, ms_total);
}

ONNXAsyncSession::~ONNXAsyncSession() {
    auto _t0 = std::chrono::steady_clock::now();
    _running = false;
    {
        std::lock_guard<std::mutex> lk(_queue_mtx);
        _input_queue.push({});
    }
    if (_worker_thread.joinable()) _worker_thread.join();
    auto _t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(_t1 - _t0).count();
    spdlog::info("[ONNX] DESTRUCTOR: join worker {}ms", ms);
}

void ONNXAsyncSession::infer_async(const float* data, int64_t size) {
    NamedTensor t;
    t.name  = _input_names[0];
    t.shape = {1, size};
    t.data.assign(data, data + size);
    std::lock_guard<std::mutex> lk(_queue_mtx);
    while (!_input_queue.empty()) _input_queue.pop();
    _input_queue.push({t});
}

void ONNXAsyncSession::infer_async(const std::vector<NamedTensor>& inputs) {
    std::lock_guard<std::mutex> lk(_queue_mtx);
    while (!_input_queue.empty()) _input_queue.pop();
    _input_queue.push(inputs);
}

std::vector<float> ONNXAsyncSession::get_latest(uint64_t last_generation,
                                                 uint64_t* generation) {
    std::lock_guard<std::mutex> lk(_output_mtx);
    uint64_t current = _output_generation.load();
    if (generation) *generation = current;
    if (!_output_ready.load() || current <= last_generation)
        return {};
    return _latest_output;
}

void ONNXAsyncSession::clear_latest() {
    std::lock_guard<std::mutex> lk(_output_mtx);
    _latest_output.clear();
    _output_generation.store(0);
    _output_ready.store(false);
}

std::vector<float> ONNXAsyncSession::infer_sync(const std::vector<NamedTensor>& inputs) {
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

    std::vector<Ort::Value> tensors;
    std::vector<const char*> in_names;
    for (auto& nt : inputs) {
        auto* ptr = const_cast<float*>(nt.data.data());
        tensors.push_back(Ort::Value::CreateTensor<float>(
            mem, ptr, nt.data.size(),
            nt.shape.data(), nt.shape.size()));
        in_names.push_back(nt.name.c_str());
    }

    std::vector<const char*> out_names;
    for (auto& n : _output_names) out_names.push_back(n.c_str());

    // 加锁: 防止与 worker 线程的 _session->Run() 并发
    std::lock_guard<std::mutex> lk(_session_mtx);
    auto outputs = _session->Run(Ort::RunOptions{nullptr},
        in_names.data(), tensors.data(), tensors.size(),
        out_names.data(), out_names.size());

    float* out_data = outputs[0].GetTensorMutableData<float>();
    return std::vector<float>(out_data, out_data + _output_size);
}

void ONNXAsyncSession::_worker() {
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    int count = 0;
    double total_ms = 0.0;

    while (_running) {
        std::vector<NamedTensor> inputs;
        {
            std::lock_guard<std::mutex> lk(_queue_mtx);
            if (!_input_queue.empty()) {
                inputs = std::move(_input_queue.front());
                _input_queue.pop();
            }
        }
        if (inputs.empty()) continue;

        auto t0 = std::chrono::steady_clock::now();

        std::vector<Ort::Value> tensors;
        std::vector<const char*> in_names;
        for (auto& nt : inputs) {
            tensors.push_back(Ort::Value::CreateTensor<float>(
                mem, nt.data.data(), nt.data.size(),
                nt.shape.data(), nt.shape.size()));
            in_names.push_back(nt.name.c_str());
        }

        std::vector<const char*> out_names;
        for (auto& n : _output_names) out_names.push_back(n.c_str());

        // 加锁: 防止与 infer_sync() 并发调用 _session->Run()
        // 用 try_lock 避免死锁: 如果主线程正在做同步推理, 跳过本次异步推理
        std::vector<float> result;
        {
            std::unique_lock<std::mutex> lk(_session_mtx, std::try_to_lock);
            if (lk.owns_lock()) {
                auto outputs = _session->Run(Ort::RunOptions{nullptr},
                    in_names.data(), tensors.data(), tensors.size(),
                    out_names.data(), out_names.size());

                float* out_data = outputs[0].GetTensorMutableData<float>();
                result.assign(out_data, out_data + _output_size);
            }
            // 锁不上就跳过 — sync 推理优先
        }

        if (!result.empty()) {
            auto t1 = std::chrono::steady_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

            {
                std::lock_guard<std::mutex> lk(_output_mtx);
                _latest_output = std::move(result);
                _output_generation.fetch_add(1);
                _output_ready.store(true);
            }

            count++;
            total_ms += ms;
            if (count % 20 == 0) {
                spdlog::info("[ONNX_ASYNC] infer={}ms  (avg over {} calls)", total_ms / count, count);
                count = 0; total_ms = 0.0;
            }
        }
    }
}
