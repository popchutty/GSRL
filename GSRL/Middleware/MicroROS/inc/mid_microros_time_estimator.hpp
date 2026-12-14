/**
 ******************************************************************************
 * @file           : mid_microros_time_estimator.hpp
 * @brief          : 根据本地与代理交换的时间戳估计时钟偏移和速率差。
 ******************************************************************************
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

// 以锚点为原点拟合本地时间与代理时间的线性关系，避免直接对绝对时间戳做浮点减法。估计器由单个任务使用，无需动态分配。
class MicroROSTimeEstimator
{
public:
    static constexpr size_t WINDOW_SIZE             = 64U;
    static constexpr int64_t TIMESTAMP_TOLERANCE_NS = 500000LL;
    static constexpr int64_t MAX_RTT_NS             = 100000000LL;
    static constexpr int64_t RTT_MARGIN_NS          = 2000000LL;
    static constexpr int64_t SKEW_OBSERVATION_NS    = 5000000000LL;
    static constexpr double MAX_SKEW_PPM            = 1000.0;

    enum class Result {
        Pending,
        Accepted,
        HighRTT,
        Invalid,
        Inconsistent,
        ClockReset
    };

    void reset()
    {
        m_count       = 0U;
        m_next        = 0U;
        m_conflicts   = 0U;
        m_localAnchor = 0;
        m_agentAnchor = 0;
        m_rate        = 1.0;
        m_inverseRate = 1.0;
        m_offset      = 0.0;
        m_ready       = false;
        m_fit         = {};
    }

    Result observe(int64_t localSend, int64_t agentReceive,
                   int64_t agentSend, int64_t localReceive)
    {
        Result result = beginObserve(localSend, agentReceive, agentSend, localReceive);
        while (result == Result::Pending) { result = stepObserve(32U); }
        return result;
    }

    // 周期同步分步拟合以限制每轮耗时，新模型提交前继续使用上次结果。
    Result beginObserve(int64_t localSend, int64_t agentReceive,
                        int64_t agentSend, int64_t localReceive)
    {
        if (m_fit.active) { return Result::Invalid; }
        if (localSend < 0 || agentReceive <= 0 || agentSend < agentReceive ||
            localReceive < localSend || localReceive - localSend > 1000000000LL) {
            return Result::Invalid;
        }
        const int64_t rtt = localReceive - localSend -
                            static_cast<int64_t>(m_rate * static_cast<double>(agentSend - agentReceive));
        if (rtt < -2 * TIMESTAMP_TOLERANCE_NS || rtt > MAX_RTT_NS) {
            return Result::Invalid;
        }
        Sample sample{localSend, agentReceive, agentSend, localReceive, std::max<int64_t>(rtt, 0)};
        if (m_count == 0U) { anchor(sample); }

        const size_t slot     = m_next;
        const Sample old      = m_samples[slot];
        const size_t oldCount = m_count;
        m_samples[slot]       = sample;
        m_count               = std::min(m_count + 1U, WINDOW_SIZE);
        m_next                = (m_next + 1U) % WINDOW_SIZE;

        int64_t minRTT = m_samples[0].rtt;
        for (size_t i = 1U; i < m_count; ++i) {
            minRTT = std::min(minRTT, m_samples[i].rtt);
        }
        if (sample.rtt > minRTT + RTT_MARGIN_NS) {
            // 保留滚动窗口内的观测，以便链路延迟持续变化后淘汰旧的最小值。
            return Result::HighRTT;
        }

        m_fit          = {};
        m_fit.active   = true;
        m_fit.rttLimit = minRTT + RTT_MARGIN_NS;
        m_fit.slot     = slot;
        m_fit.oldCount = oldCount;
        m_fit.old      = old;
        m_fit.sample   = sample;
        return Result::Pending;
    }

    Result stepObserve(size_t workBudget)
    {
        if (!m_fit.active) { return Result::Invalid; }
        // 将准备、回归和偏移投影都拆分执行，避免最后一步集中处理整个窗口。
        while (workBudget > 0U) {
            if (m_fit.stage == Stage::Prepare) {
                prepareSample(m_samples[m_fit.i]);
                --workBudget;
                if (++m_fit.i == m_count) {
                    m_fit.i     = 0U;
                    m_fit.stage = Stage::Pairs;
                }
                continue;
            }
            if (m_fit.stage == Stage::Regression) {
                regressSample(m_samples[m_fit.i]);
                --workBudget;
                if (++m_fit.i == m_count) { beginProjection(); }
                continue;
            }
            if (m_fit.stage == Stage::Projection) {
                projectSample(m_samples[m_fit.i]);
                --workBudget;
                if (++m_fit.i == m_count) { return completeObservation(commitFit()); }
                continue;
            }
            const auto &s = m_samples[m_fit.i];
            if (s.rtt > m_fit.rttLimit) {
                ++m_fit.i;
                m_fit.j = 0U;
                --workBudget;
            } else {
                const auto &u = m_samples[m_fit.j];
                --workBudget;
                if (u.rtt <= m_fit.rttLimit) {
                    const double delta      = static_cast<double>(s.agentReceive - u.agentSend) * 0.000001;
                    const double difference = lowerBase(s) - upperBase(u);
                    if (delta > 0.0) {
                        m_fit.qLower = std::max(m_fit.qLower, difference / delta);
                    } else if (delta < 0.0) {
                        m_fit.qUpper = std::min(m_fit.qUpper, difference / delta);
                    } else if (difference > 0.0) {
                        return completeObservation(false);
                    }
                }
                if (++m_fit.j >= m_count) {
                    m_fit.j = 0U;
                    ++m_fit.i;
                }
            }
            if (m_fit.i == m_count) {
                if (m_fit.used == 0U || m_fit.qLower > m_fit.qUpper) { return completeObservation(false); }
                m_fit.estimateSkew = m_fit.used >= 4U && m_fit.latest - m_fit.earliest >= SKEW_OBSERVATION_NS;
                if (m_fit.estimateSkew) {
                    m_fit.meanX = m_fit.sumX / m_fit.sumWeight;
                    m_fit.meanY = m_fit.sumY / m_fit.sumWeight;
                    m_fit.i     = 0U;
                    m_fit.stage = Stage::Regression;
                } else {
                    beginProjection();
                }
            }
        }
        return Result::Pending;
    }

    int64_t epoch(int64_t local) const
    {
        if (!m_ready) { return 0; }
        const double relative = (static_cast<double>(local - m_localAnchor) - m_offset) * m_inverseRate;
        return m_agentAnchor + static_cast<int64_t>(std::llround(relative));
    }

    int64_t durationToEpoch(int64_t localDuration) const
    {
        return static_cast<int64_t>(std::llround(static_cast<double>(localDuration) * m_inverseRate));
    }

    bool ready() const { return m_ready; }
    double localToEpochRate() const { return m_inverseRate; }

private:
    enum class Stage {
        Prepare,
        Pairs,
        Regression,
        Projection
    };
    struct Sample {
        int64_t localSend    = 0;
        int64_t agentReceive = 0;
        int64_t agentSend    = 0;
        int64_t localReceive = 0;
        int64_t rtt          = 0;
    };

    struct Fit {
        Stage stage     = Stage::Prepare;
        bool active     = false;
        bool clockReset = false;
        size_t i        = 0U;
        size_t j        = 0U;
        size_t slot     = 0U;
        size_t oldCount = 0U;
        Sample old{};
        Sample sample{};
        int64_t rttLimit   = 0;
        double qLower      = -MAX_SKEW_PPM;
        double qUpper      = MAX_SKEW_PPM;
        uint32_t used      = 0U;
        int64_t earliest   = std::numeric_limits<int64_t>::max();
        int64_t latest     = 0;
        double sumWeight   = 0.0;
        double sumX        = 0.0;
        double sumY        = 0.0;
        bool estimateSkew  = false;
        double meanX       = 0.0;
        double meanY       = 0.0;
        double covariance  = 0.0;
        double variance    = 0.0;
        double q           = 0.0;
        double bLower      = -std::numeric_limits<double>::infinity();
        double bUpper      = std::numeric_limits<double>::infinity();
        double midpointSum = 0.0;
    };

    void anchor(const Sample &sample)
    {
        m_localAnchor = sample.localSend + (sample.localReceive - sample.localSend) / 2;
        m_agentAnchor = sample.agentReceive + (sample.agentSend - sample.agentReceive) / 2;
    }

    double lowerBase(const Sample &s) const
    {
        return static_cast<double>((s.localSend - m_localAnchor) - (s.agentReceive - m_agentAnchor)) - TIMESTAMP_TOLERANCE_NS;
    }

    double upperBase(const Sample &s) const
    {
        return static_cast<double>((s.localReceive - m_localAnchor) - (s.agentSend - m_agentAnchor)) + TIMESTAMP_TOLERANCE_NS;
    }

    void prepareSample(const Sample &s)
    {
        // 每个样本限制偏移量的上下界。令每个下界均不超过任一上界，即可求得频偏的可行区间。
        if (s.rtt > m_fit.rttLimit) { return; }
        ++m_fit.used;
        m_fit.earliest = std::min(m_fit.earliest, s.agentReceive);
        m_fit.latest   = std::max(m_fit.latest, s.agentSend);
        const double w = weight(s);
        m_fit.sumWeight += w;
        m_fit.sumX += w * midpointAgent(s);
        m_fit.sumY += w * midpointOffset(s);
    }

    void regressSample(const Sample &s)
    {
        if (s.rtt > m_fit.rttLimit) { return; }
        const double w  = weight(s);
        const double dx = midpointAgent(s) - m_fit.meanX;
        m_fit.covariance += w * dx * (midpointOffset(s) - m_fit.meanY);
        m_fit.variance += w * dx * dx;
    }

    void beginProjection()
    {
        double q = 0.0;
        if (m_fit.estimateSkew && m_fit.variance > 0.0) { q = m_fit.covariance / m_fit.variance * 1000000.0; }
        // 观测时长不足时，若可行则优先取单位速率。
        m_fit.q     = std::clamp(q, m_fit.qLower, m_fit.qUpper);
        m_fit.i     = 0U;
        m_fit.stage = Stage::Projection;
    }

    void projectSample(const Sample &s)
    {
        if (s.rtt > m_fit.rttLimit) { return; }
        const double q = m_fit.q;
        m_fit.bLower   = std::max(m_fit.bLower, lowerBase(s) - q * static_cast<double>(s.agentReceive - m_agentAnchor) * 0.000001);
        m_fit.bUpper   = std::min(m_fit.bUpper, upperBase(s) - q * static_cast<double>(s.agentSend - m_agentAnchor) * 0.000001);
        m_fit.midpointSum += weight(s) * (midpointOffset(s) * 1000000000.0 - q * midpointAgent(s) * 1000.0);
    }

    bool commitFit()
    {
        if (m_fit.bLower > m_fit.bUpper + 1.0) { return false; }
        if (m_fit.bLower > m_fit.bUpper) { m_fit.bUpper = m_fit.bLower; }
        // 利用 NTP 中点在可行区间内选择偏移，区间修正值直接替换 NTP 偏移。
        m_offset      = std::clamp(m_fit.midpointSum / m_fit.sumWeight, m_fit.bLower, m_fit.bUpper);
        m_rate        = 1.0 + m_fit.q * 0.000001;
        m_inverseRate = 1.0 / m_rate;
        m_ready       = true;
        return true;
    }

    Result completeObservation(bool success)
    {
        m_fit.active = false;
        if (success) {
            m_conflicts = 0U;
            return m_fit.clockReset ? Result::ClockReset : Result::Accepted;
        }
        m_samples[m_fit.slot] = m_fit.old;
        m_count               = m_fit.oldCount;
        m_next                = m_fit.slot;
        if (++m_conflicts < 3U) { return Result::Inconsistent; }
        // 下轮拟合新窗口的首个样本。
        const Sample sample = m_fit.sample;
        reset();
        const auto result = beginObserve(sample.localSend, sample.agentReceive, sample.agentSend, sample.localReceive);
        m_fit.clockReset  = true;
        return result;
    }

    double midpointAgent(const Sample &s) const
    {
        return static_cast<double>((s.agentReceive - m_agentAnchor) + (s.agentSend - s.agentReceive) / 2) * 0.000000001;
    }

    double midpointOffset(const Sample &s) const
    {
        const int64_t local = (s.localSend - m_localAnchor) + (s.localReceive - s.localSend) / 2;
        return static_cast<double>(local) * 0.000000001 - midpointAgent(s);
    }

    static double weight(const Sample &s)
    {
        const double delayMs = static_cast<double>(s.rtt) * 0.000001 + 1.0;
        return 1.0 / (delayMs * delayMs);
    }

    std::array<Sample, WINDOW_SIZE> m_samples{};
    size_t m_count        = 0U;
    size_t m_next         = 0U;
    uint32_t m_conflicts  = 0U;
    int64_t m_localAnchor = 0;
    int64_t m_agentAnchor = 0;
    double m_rate         = 1.0;
    double m_inverseRate  = 1.0;
    double m_offset       = 0.0;
    bool m_ready          = false;
    Fit m_fit{};
};
