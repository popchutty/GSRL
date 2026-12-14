/**
 ******************************************************************************
 * @file           : mid_microros_epoch_clock.hpp
 * @brief          : 根据校时估计将本地时钟读数映射到代理纪元时间。
 ******************************************************************************
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// 更新模型时将速率偏差转换为 Q40 定点数，发布时只做整数运算，相位调整速率上限为 500 ppm。
class MicroROSEpochClock
{
public:
    static constexpr int64_t RATE_SCALE   = 1LL << 40;
    static constexpr int64_t SLEW_DIVISOR = 2000LL;

    void reset() { *this = {}; }

    void update(int64_t local, int64_t targetEpoch, double targetRate)
    {
        const int64_t deviation = static_cast<int64_t>(std::llround((targetRate - 1.0) * RATE_SCALE));
        if (!m_ready || local < m_local) {
            m_ready              = true;
            m_epoch              = targetEpoch;
            m_local              = local;
            m_slewFraction       = 0;
            m_effectiveDeviation = deviation;
        } else {
            // 先按旧目标推进时钟，使新观测不会改变已发布的时间。
            (void)read(local);
        }
        m_targetLocal = local;
        m_targetEpoch = targetEpoch;
        m_targetLast  = targetEpoch;
        m_deviation   = deviation;
    }

    int64_t read(int64_t local)
    {
        if (!m_ready || local < m_local) { return m_epoch; }
        const int64_t target  = m_targetEpoch + scale(local - m_targetLocal, m_deviation);
        const int64_t elapsed = local - m_local;
        if (elapsed > 0) {
            const int64_t advance = target - m_targetLast;
            const int64_t error   = target - (m_epoch + advance);
            int64_t correction    = 0;
            int64_t limit         = 0;
            if (error != 0) {
                const int64_t budget = elapsed + m_slewFraction;
                if (budget <= UINT32_MAX) {
                    const auto shortBudget = static_cast<uint32_t>(budget);
                    limit                  = shortBudget / static_cast<uint32_t>(SLEW_DIVISOR);
                    m_slewFraction         = shortBudget % static_cast<uint32_t>(SLEW_DIVISOR);
                } else {
                    limit          = budget / SLEW_DIVISOR;
                    m_slewFraction = budget % SLEW_DIVISOR;
                }
                correction = std::clamp(error, -limit, limit);
            } else {
                m_slewFraction = 0;
            }
            m_epoch += advance + correction;
            m_effectiveDeviation = m_deviation;
            if (correction != 0) {
                if (correction == limit || correction == -limit) {
                    m_effectiveDeviation += correction > 0 ? RATE_SCALE / SLEW_DIVISOR : -RATE_SCALE / SLEW_DIVISOR;
                } else {
                    // 只有收敛前的最后一段需要除法，其余时段使用 32 位整数计算调整量。
                    int64_t phase    = correction;
                    int64_t interval = elapsed;
                    while (phase > 8000000LL || phase < -8000000LL) {
                        phase /= 2;
                        interval /= 2;
                    }
                    m_effectiveDeviation += phase * RATE_SCALE / interval;
                }
            }
            m_local      = local;
            m_targetLast = target;
        }
        // 同一个 RTC 计时单位内重复读取时，新的偏移量不能造成时间跳变。
        return m_epoch;
    }

    int64_t durationToEpoch(int64_t duration) const { return scale(duration, m_effectiveDeviation); }
    bool ready() const { return m_ready; }

private:
    static int64_t scale(int64_t duration, int64_t deviation)
    {
        // 拆分乘积以避免长时间失同步或 DWT 时间差为负时溢出，模型速率偏差在正负 1000 ppm 以内。
        const uint64_t magnitude = duration < 0 ? 0ULL - static_cast<uint64_t>(duration) : static_cast<uint64_t>(duration);
        const uint64_t rate      = deviation < 0 ? static_cast<uint64_t>(-deviation) : static_cast<uint64_t>(deviation);
        const uint64_t whole     = (magnitude >> 32U) * rate;
        const uint64_t fraction  = (magnitude & 0xffffffffULL) * rate + ((whole & 0xffULL) << 32U);
        const int64_t correction = static_cast<int64_t>((whole >> 8U) + ((fraction + (1ULL << 39U)) >> 40U));
        return duration + ((duration < 0) != (deviation < 0) ? -correction : correction);
    }

    bool m_ready                 = false;
    int64_t m_local              = 0;
    int64_t m_epoch              = 0;
    int64_t m_targetLocal        = 0;
    int64_t m_targetEpoch        = 0;
    int64_t m_targetLast         = 0;
    int64_t m_deviation          = 0;
    int64_t m_effectiveDeviation = 0;
    int64_t m_slewFraction       = 0;
};
