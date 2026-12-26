#pragma once
#include <condition_variable>
#include <mutex>
#include <thread>
#include <exception>
#include <utility>

// One decoded frame may wait for the consumer. The producer blocks instead
// of dropping frames when analysis is slower than decoding.
class PrefetchReader {
    cv::VideoCapture& input;
    std::mutex mutex;
    std::condition_variable ready;
    cv::Mat pending;
    bool stopped=false, finished=false;
    std::exception_ptr error;
    std::thread worker;

    void decode() {
        try {
            for (;;) {
                cv::Mat next;
                if (!input.read(next)) break;
                std::unique_lock<std::mutex> lock(mutex);
                ready.wait(lock,[this]{return stopped || pending.empty();});
                if (stopped) break;
                pending=std::move(next);
                ready.notify_all();
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            error=std::current_exception();
        }
        std::lock_guard<std::mutex> lock(mutex);
        finished=true;
        ready.notify_all();
    }
public:
    explicit PrefetchReader(cv::VideoCapture& reader):input(reader),worker(&PrefetchReader::decode,this){}
    ~PrefetchReader() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopped=true;
        }
        ready.notify_all();
        worker.join();
    }
    bool read(cv::Mat& frame) {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock,[this]{return !pending.empty() || finished;});
        if (pending.empty()) {
            if (error) std::rethrow_exception(error);
            return false;
        }
        frame=std::move(pending);
        ready.notify_all();
        return true;
    }
};
