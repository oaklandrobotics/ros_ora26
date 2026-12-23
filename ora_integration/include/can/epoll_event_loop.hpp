#ifndef EPOLL_EVENT_LOOP_HPP
#define EPOLL_EVENT_LOOP_HPP

#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <iostream>
#include <functional>
#include <vector>
#include <unistd.h>
#include <memory>
#include <atomic>
#include <cerrno>
#include <cstring>

using std::placeholders::_1;
using Callback = std::function<void(uint32_t)>;

class EpollEventLoop
{
  public:
    struct EventContext
    {
      int fd;
      Callback callback;
    };

    using EvtId = EventContext*;

    EpollEventLoop();
    ~EpollEventLoop();

    bool register_event(EvtId* p_evt, int fd, uint32_t events, const Callback& callback);
    bool deregister_event(EvtId evt);
    bool prepare_run() noexcept;
    bool run();
    void drop_event(EvtId evt);
    bool stop_loop() noexcept;
    bool stop_requested();
    void on_shutdown_event(uint32_t event_mask);

  private:
    static constexpr size_t kMaxEventsPerIteration = 16;
    int epollfd = -1;
    std::vector<std::unique_ptr<EventContext>> events_;
    int n_triggered_events_ = 0;
    struct epoll_event triggered_events_[kMaxEventsPerIteration];

    EvtId shutdown_ctx = nullptr;
    int shutdown_fd_;
    std::atomic<bool> stop_requested_ = false;
};

class EpollEvent
{
  public:
    bool init(EpollEventLoop* event_loop, const Callback& callback);
    void deinit();

    bool set();

  private:
    void on_trigger(uint32_t event_id);

    EpollEventLoop* event_loop_;
    int fd_ = -1;
    EpollEventLoop::EventContext* evt_;
    Callback callback_;
};

#endif // EPOLL_EVENT_LOOP_HPP