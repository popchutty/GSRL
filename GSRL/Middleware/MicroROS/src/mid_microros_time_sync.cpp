/**
 ******************************************************************************
 * @file           : mid_microros_time_sync.cpp
 * @brief          : 对接 XRCE 会话校时回调，将时间戳样本送入估计器并更新纪元时钟。
 ******************************************************************************
 */

#include "mid_microros_time_sync.h"
#include "mid_microros_time_estimator.hpp"
#include "mid_microros_epoch_clock.hpp"

#include <uxr/client/core/session/session.h>
#include <uxr/client/util/time.h>

namespace
{
    MicroROSTimeEstimator estimator;
    MicroROSEpochClock epochClock;
    uxrSession *activeSession              = nullptr;
    int64_t attemptStart                   = 0;
    int64_t attemptEnd                     = 0;
    bool waitingForReply                   = false;
    bool validReply                        = false;
    bool asynchronous                      = false;
    bool sampleQueued                      = false;
    bool fitting                           = false;
    GSRLMicroROSTimeSyncStatus asyncStatus = GSRL_TIME_SYNC_IDLE;

    struct Exchange {
        int64_t localSend    = 0;
        int64_t agentReceive = 0;
        int64_t agentSend    = 0;
        int64_t localReceive = 0;
    } queuedExchange;

    bool applyResult(MicroROSTimeEstimator::Result result, uxrSession *session,
                     int64_t localReceive)
    {
        if (result == MicroROSTimeEstimator::Result::Invalid ||
            result == MicroROSTimeEstimator::Result::Inconsistent) {
            return false;
        }
        if (result == MicroROSTimeEstimator::Result::ClockReset) {
            epochClock.reset(); // 确认时间跳变后重新建立时间基准。
        }
        if (epochClock.ready() && result != MicroROSTimeEstimator::Result::HighRTT) {
            const int64_t local = uxr_nanos();
            epochClock.update(local, estimator.epoch(local), estimator.localToEpochRate());
        }
        // 同步更新库内部毫秒时间接口使用的偏移量。
        session->time_offset = localReceive - estimator.epoch(localReceive);
        return estimator.ready();
    }

    // 底层回调依次传入本地接收、代理接收、代理发送和本地发送时间。
    void timeReply(uxrSession *session, int64_t localReceive, int64_t agentReceive,
                   int64_t agentSend, int64_t localSend, void *)
    {
        if (!waitingForReply || session != activeSession ||
            localSend < attemptStart || localSend > attemptEnd || validReply ||
            (asynchronous && localReceive > attemptEnd)) {
            return;
        }
        const Exchange sample{localSend, agentReceive, agentSend, localReceive};
        if (asynchronous) {
            // 回调立即返回接收循环，拟合留到本轮发布后分步执行。
            queuedExchange  = sample;
            sampleQueued    = true;
            waitingForReply = false;
        } else {
            const auto result = estimator.observe(localSend, agentReceive, agentSend, localReceive);
            validReply        = applyResult(result, session, localReceive);
        }
    }
}

extern "C" bool __real_uxr_sync_session(uxrSession *session, int timeout);

// 通过链接器包装已有静态库的函数，无需访问 RMW 私有结构。
extern "C" bool __wrap_uxr_sync_session(uxrSession *session, int timeout)
{
    if (session == nullptr || timeout <= 0) {
        return false;
    }
    if (asyncStatus == GSRL_TIME_SYNC_PENDING) { return false; }
    asynchronous = false;
    if (activeSession != session) {
        estimator.reset();
        epochClock.reset();
        activeSession = session;
    }
    uxr_set_time_callback(session, timeReply, nullptr);
    const bool wasSynchronized = estimator.ready();
    const int64_t deadline     = uxr_nanos() + static_cast<int64_t>(timeout) * 1000000LL;
    bool success               = false;
    // 过期响应可能结束底层调用，在原超时范围内重试，只接受与本次请求匹配的样本。
    for (unsigned retry = 0U; retry < 3U; ++retry) {
        attemptStart = uxr_nanos();
        attemptEnd   = deadline;
        if (attemptStart >= deadline) { break; }
        const int remaining  = static_cast<int>((deadline - attemptStart + 999999LL) / 1000000LL);
        validReply           = false;
        waitingForReply      = true;
        const bool exchanged = __real_uxr_sync_session(session, remaining);
        waitingForReply      = false;
        if (exchanged && validReply) {
            success = true;
            break;
        }
        if (!exchanged) { break; }
    }
    session->synchronized = success || wasSynchronized;
    return success;
}

extern "C" int64_t __wrap_uxr_epoch_nanos(uxrSession *session)
{
    if (session == nullptr || session != activeSession || !estimator.ready()) { return 0; }
    const int64_t local = uxr_nanos();
    if (!epochClock.ready()) { epochClock.update(local, estimator.epoch(local), estimator.localToEpochRate()); }
    return epochClock.read(local);
}

extern "C" int microros_time_sync_start(int timeoutMs)
{
    if (activeSession == nullptr || timeoutMs <= 0 || asyncStatus == GSRL_TIME_SYNC_PENDING) { return 0; }
    asynchronous    = true;
    validReply      = false;
    sampleQueued    = false;
    fitting         = false;
    asyncStatus     = GSRL_TIME_SYNC_PENDING;
    attemptStart    = uxr_nanos();
    attemptEnd      = attemptStart + static_cast<int64_t>(timeoutMs) * 1000000LL;
    waitingForReply = true;
    uxr_set_time_callback(activeSession, timeReply, nullptr);
    // XRCE 发送时间戳后仅做一次零超时轮询，后续应答由执行器接收。
    (void)__real_uxr_sync_session(activeSession, 0);
    activeSession->synchronized = estimator.ready();
    return 1;
}

extern "C" int microros_time_sync_pending(void)
{
    return asyncStatus == GSRL_TIME_SYNC_PENDING ? 1 : 0;
}

extern "C" GSRLMicroROSTimeSyncStatus microros_time_sync_poll(int receive)
{
    if (asyncStatus != GSRL_TIME_SYNC_PENDING) { return GSRL_TIME_SYNC_IDLE; }
    if (waitingForReply) {
        // 仅有发布端且没有执行器时，由工作任务以零超时轮询会话。
        if (receive) { (void)uxr_run_session_timeout(activeSession, 0); }
        if (waitingForReply) {
            if (uxr_nanos() < attemptEnd) { return GSRL_TIME_SYNC_PENDING; }
            waitingForReply             = false;
            asyncStatus                 = GSRL_TIME_SYNC_IDLE;
            activeSession->synchronized = estimator.ready();
            return GSRL_TIME_SYNC_FAILED;
        }
    }
    if (!sampleQueued && !fitting) { return GSRL_TIME_SYNC_PENDING; }
    MicroROSTimeEstimator::Result result;
    if (sampleQueued) {
        sampleQueued = false;
        result       = estimator.beginObserve(queuedExchange.localSend, queuedExchange.agentReceive,
                                              queuedExchange.agentSend, queuedExchange.localReceive);
    } else {
        result = estimator.stepObserve(8U);
    }
    fitting            = result == MicroROSTimeEstimator::Result::Pending;
    const bool success = !fitting && applyResult(result, activeSession, queuedExchange.localReceive);
    if (fitting) { return GSRL_TIME_SYNC_PENDING; }
    activeSession->synchronized = estimator.ready();
    asyncStatus                 = GSRL_TIME_SYNC_IDLE;
    return success ? GSRL_TIME_SYNC_SUCCEEDED : GSRL_TIME_SYNC_FAILED;
}

extern "C" int64_t __wrap_uxr_epoch_millis(uxrSession *session)
{
    return __wrap_uxr_epoch_nanos(session) / 1000000LL;
}

extern "C" void microros_time_sync_reset(void)
{
    estimator.reset();
    epochClock.reset();
    activeSession   = nullptr;
    waitingForReply = false;
    validReply      = false;
    asynchronous    = false;
    sampleQueued    = false;
    fitting         = false;
    asyncStatus     = GSRL_TIME_SYNC_IDLE;
}

extern "C" int64_t microros_duration_to_epoch_nanos(int64_t localDuration)
{
    return epochClock.ready() ? epochClock.durationToEpoch(localDuration) : estimator.durationToEpoch(localDuration);
}
