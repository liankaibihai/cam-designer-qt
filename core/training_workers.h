#pragma once

#include <QThreadPool>
#include <QtConcurrentRun>
#include <algorithm>
#include <atomic>
#include <exception>
#include <vector>

namespace cam {

// Reuse the training pool for consecutive batches. Wait for every worker
// before returning, including when a worker throws.
class TrainingWorkers {
public:
    void set_count(int count) {
        count_ = count;
        pool_.setMaxThreadCount(std::max(1, count - 1));
        tasks_.reserve(count - 1);
    }

    int count() const { return count_; }

    template<class Work>
    void run(int workers, const Work& work) {
        std::exception_ptr error;
        try {
            for (int i = 1; i < workers; ++i) tasks_.push_back(QtConcurrent::run(&pool_, work));
            work();
        } catch (...) {
            error = std::current_exception();
        }
        for (auto& task : tasks_) {
            try {
                task.waitForFinished();
            } catch (...) {
                if (!error) error = std::current_exception();
            }
        }
        tasks_.clear();
        if (error) std::rethrow_exception(error);
    }

    template<class Work>
    void for_each(size_t size, const Work& work) {
        std::atomic<size_t> next{0};
        run(static_cast<int>(std::min(size, static_cast<size_t>(count_))), [&] {
            for (size_t i = next.fetch_add(1, std::memory_order_relaxed); i < size;
                 i = next.fetch_add(1, std::memory_order_relaxed)) work(i);
        });
    }

private:
    int count_ = 1;
    QThreadPool pool_;
    std::vector<QFuture<void>> tasks_;
};

} // namespace cam
