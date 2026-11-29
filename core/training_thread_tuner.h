#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <vector>

namespace cam {

// Times come from completed candidate sweeps. Once a stage finishes, narrow
// the search around its median-time winner, down to adjacent worker counts.
class TrainingThreadTuner {
public:
    TrainingThreadTuner(int limit, int training_rounds)
        : limit_(limit), best_(limit), stride_(1 + (limit - 1) / 4),
          budget_(training_rounds / 3), warmup_(std::clamp(training_rounds / 10, 1, 32)),
          confirmation_round_(training_rounds >= 240 ? std::min(200, training_rounds / 2) : 0) {
        if (limit == 1 || budget_ < 6) return;
        add(limit);
        if (budget_ >= 15) {
            for (int count = limit - stride_; count > 1; count -= stride_) add(count);
            add(1);
        } else {
            stride_ = std::max(1, limit / 2);
            add(limit - stride_);
        }
        start_stage();
    }

    bool measuring() const { return !trials_.empty(); }
    int workers() const { return measuring() && warmup_ == 0 ? trials_[trial_index()].workers : best_; }

    void begin_round(int round) {
        // Later rounds use denser routes. Recheck any early downshift against full
        // concurrency and an intermediate count after caches and CPU clocks settle.
        if (round != confirmation_round_ || measuring() || best_ == limit_) return;
        add(best_);
        if (limit_ - best_ > 1) add(best_ + (limit_ - best_) / 2);
        add(limit_);
        repetitions_ = 7;
        stride_ = 1;
        start_stage();
    }

    void record(double seconds, int segments) {
        if (!measuring()) return;
        if (warmup_ > 0) {
            --warmup_;
            return;
        }
        // Sampling density increases during training. Compare cost per segment,
        // alternating the trial order to spread changes in load across settings.
        trials_[trial_index()].times[sample_ / trials_.size()] = seconds / segments;
        if (++sample_ < repetitions_ * trials_.size()) return;
        double fastest = std::numeric_limits<double>::infinity();
        for (auto& trial : trials_) {
            std::sort(trial.times.begin(), trial.times.begin() + repetitions_);
            const double median = trial.times[repetitions_ / 2];
            if (median < fastest) {
                fastest = median;
                best_ = trial.workers;
            }
        }
        trials_.clear();
        if (stride_ == 1) return;
        stride_ = (stride_ + 1) / 2;
        add(best_);
        add(best_ - stride_);
        add(best_ + stride_);
        start_stage();
    }

private:
    struct Trial {
        int workers;
        std::array<double, 7> times{};
    };

    void add(int workers) {
        if (workers >= 1 && workers <= limit_) trials_.push_back({workers});
    }
    void start_stage() {
        const int cost = static_cast<int>(trials_.size() * repetitions_);
        if (trials_.size() < 2 || cost > budget_) trials_.clear();
        else budget_ -= cost;
        sample_ = 0;
    }
    size_t trial_index() const {
        const size_t index = sample_ % trials_.size();
        return (sample_ / trials_.size()) % 2 == 0 ? index : trials_.size() - 1 - index;
    }

    int limit_;
    int best_;
    int stride_;
    int budget_;
    int warmup_;
    int confirmation_round_;
    size_t repetitions_ = 3;
    size_t sample_ = 0;
    std::vector<Trial> trials_;
};

} // namespace cam
