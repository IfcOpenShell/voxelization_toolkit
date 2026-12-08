#ifndef VOXEL_OPERATION_PROGRESS_H
#define VOXEL_OPERATION_PROGRESS_H
#include "voxel_export.h"
#include <algorithm>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <utility>

namespace voxel_progress {
struct event {
    std::string command, phase;
    double completed, total, fraction;
};
using callback = std::function<void(const event&)>;
// Invocation-local reporting, independent of console verbosity. Algorithms can
// also be instrumented directly by establishing a scope around a native call.
struct context { callback sink; std::string command; };
// A single exported accessor shares state across native DLL boundaries too.
VOXEL_API context& current();
class scope {
    callback previous_;
    std::string command_;
public:
    scope(std::string command, callback cb)
        : previous_(std::move(current().sink)), command_(std::move(current().command)) {
        current().sink=std::move(cb); current().command=std::move(command);
    }
    ~scope() { current().sink=std::move(previous_); current().command=std::move(command_); }
    scope(const scope&)=delete;
    scope& operator=(const scope&)=delete;
};
class reporter {
    callback callback_=current().sink;
    std::string command_=current().command, phase_;
    double total_, start_, span_, last_=-1;
    std::chrono::steady_clock::time_point emitted_{};
    std::mutex mutex_;
public:
    reporter(std::string phase,double total,double start=0,double end=1)
        : phase_(std::move(phase)), total_(total), start_(start), span_(end-start) { update(0); }
    void update(double completed) {
        if(!callback_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        completed=std::clamp(completed,0.,total_);
        if(completed<=last_) return;
        const auto now=std::chrono::steady_clock::now();
        if(last_>=0 && completed<total_ && now-emitted_<std::chrono::milliseconds(100)) return;
        last_=completed; emitted_=now;
        callback_({command_,phase_,completed,total_,start_+span_*(total_ ? completed/total_ : 1.)});
    }
    void finish() { update(total_); }
};
}
#endif
