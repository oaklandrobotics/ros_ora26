#include "../../include/can/epoll_event_loop.hpp"

EpollEventLoop::EpollEventLoop()
{
  // Open an epoll file descriptor (epollfd) to monitor for CAN events
  epollfd = epoll_create1(EPOLL_CLOEXEC);

  if (epollfd == -1)
  {
    throw std::system_error(errno, std::generic_category(), "Error occurred when attempting to open epoll file descriptor");
  }

  // Create eventfd used for shutdown
  shutdown_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);

  if (shutdown_fd_ == -1)
  {
    auto err = errno;

    close(epollfd);
    throw std::system_error(err, std::generic_category(), "Error occurred when attempting to create shutdown file descriptor");
  }

  // Register that event to call during shutdown
  // Pass a blank callback
  try
  {
    auto reg = register_event(
      &shutdown_ctx, shutdown_fd_, EPOLLIN,
      [this](uint32_t event_mask)
      {
        on_shutdown_event(event_mask);
      }
    );

    if (!reg)
    {
      throw std::runtime_error("Error occurred when attempting to create shutdown event");
    }
  }
  catch (...)
  {
    close(shutdown_fd_);
    close(epollfd);
    
    throw;
  }
}

EpollEventLoop::~EpollEventLoop()
{
  close(shutdown_fd_);
  close(epollfd);
}

bool EpollEventLoop::register_event(EvtId* p_evt, int fd, uint32_t events, const Callback& callback)
{
  // Associate a callback to each file descriptor
  std::unique_ptr<EventContext> ctx = std::make_unique<EventContext>();
  ctx->fd = fd;
  ctx->callback = callback;

  auto ptr = ctx.get();
  events_.push_back(std::move(ctx));

  struct epoll_event ev;
  ev.events = events;
  ev.data.ptr = ptr;

  // Add the epoll events to the epollfd
  if (epoll_ctl(epollfd, EPOLL_CTL_ADD, fd, &ev) == -1)
  {
    events_.pop_back(); // Cleanup the dynamically allocated EventContext in case of failure
    return false;
  }

  if (p_evt) *p_evt = ptr;

  return true;
}

bool EpollEventLoop::deregister_event(EvtId evt)
{
  if (evt == nullptr)
  {
    return false;
  }

  auto iter = std::find_if(events_.begin(), events_.end(), [evt](const auto & unique_ptr) {
    return unique_ptr.get() == evt;
  });

  if (iter == events_.end())
  {
    return false;
  }

  if (epoll_ctl(epollfd, EPOLL_CTL_DEL, evt->fd, nullptr) == -1)
  {
    return false;
  }

  drop_event(evt);
  events_.erase(iter);

  return true;
}

bool EpollEventLoop::prepare_run() noexcept
{
  // Consume the counter by reading the shutdown_fd_
  uint64_t val;
  while (read(shutdown_fd_, &val, sizeof(val)) != sizeof(val))
  {
    auto err = errno;
    if (err != EINTR)
    {
      if (err == EAGAIN)
      {
        break;
      }
      else
      {
        std::cerr << "Error (" << std::to_string(err) << ") occurred when preparing run: " << std::strerror(err);
        return false;
      }
    }
  }

  n_triggered_events_ = 0;
  stop_requested_ = false;
  return true;
}

bool EpollEventLoop::run()
{
  // Continue until there are no registered fds (Continue while CAN socket is registered)
  while (events_.size() > 0 && !stop_requested_)
  {
    // Wait indefinitely for events to be triggered
    n_triggered_events_ = epoll_wait(epollfd, triggered_events_, kMaxEventsPerIteration, 100);

    if (stop_requested_)
    {
      return true;
    }

    if (n_triggered_events_ == -1)
    {
      return false;
    }

    // Process each event returned by epoll_wait
    for (int i = 0; i < n_triggered_events_; ++i)
    {
      if (triggered_events_[i].data.ptr != nullptr)
      {
        EventContext* handler = static_cast<EventContext*>(triggered_events_[i].data.ptr);

        // Execute the callback associated with the fd
        handler->callback(triggered_events_[i].events);
      }

      if (stop_requested_)
      {
        return true;
      }
    }
  }

  return true;
}

void EpollEventLoop::drop_event(EvtId evt)
{
  for (int i = 0; i < n_triggered_events_; ++i)
  {
    if (reinterpret_cast<EventContext*>(triggered_events_[i].data.ptr) == evt)
    {
      triggered_events_[i].data.ptr = nullptr;
    }
  }
}

bool EpollEventLoop::stop_loop() noexcept
{
  stop_requested_ = true;

  const uint64_t val = 1;

  while (write(shutdown_fd_, &val, sizeof(val)) != sizeof(val))
  {
    auto err = errno;
    if (err != EINTR)
    {
      return err == EAGAIN;
    }
  }

  return true;
}

bool EpollEventLoop::stop_requested()
{
  return stop_requested_.load();
}

void EpollEventLoop::on_shutdown_event(uint32_t event_mask)
{
  (void)event_mask;
  // Consume the counter by reading the shutdown_fd_
  uint64_t val;

  while (read(shutdown_fd_, &val, sizeof(val)) != sizeof(val))
  {
    auto err = errno;
    if (err != EINTR)
    {
      if (err == EAGAIN)
      {
        return;
      }
      else
      {
        std::cerr << "Error (" << std::to_string(err) << ") occurred during shutdown event: " << std::strerror(err);
        return;
      }
    }
  }
}

bool EpollEvent::init(EpollEventLoop* event_loop, const Callback& callback)
{
  event_loop_ = event_loop;
  callback_ = callback;

  fd_ = eventfd(0, 0);
  if (fd_ < 0)
  {
    return false;
  }

  if (!event_loop->register_event(&evt_, fd_, EPOLLIN, std::bind(&EpollEvent::on_trigger, this, _1)))
  {
    close(fd_);
    std::cerr << "Failed to register event" << std::endl;
    return false;
  }

  return true;
}

void EpollEvent::deinit()
{
  event_loop_->deregister_event(evt_);
  close(fd_);
  fd_ = -1;
}

bool EpollEvent::set()
{
  const uint64_t val = 1;

  if (write(fd_, &val, sizeof(val)) != sizeof(val))
  {
    return false;
  }

  return true;
}

void EpollEvent::on_trigger(uint32_t event_id)
{
  uint64_t val;
  if (read(fd_, &val, sizeof(val)) != sizeof(val))
  {
    std::cerr << "Failed to read eventfd" << std::endl;
    return;
  }

  callback_(event_id);
}