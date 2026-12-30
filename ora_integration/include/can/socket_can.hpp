#ifndef SOCKET_CAN_HPP
#define SOCKET_CAN_HPP

#include "epoll_event_loop.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <string>
#include <functional>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/types.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <cerrno>
#include <net/if.h>
#include <sys/ioctl.h>

using FrameProcessor = std::function<void(const can_frame&)>;
using ErrorProcessor = std::function<void(const int)>;

class SocketCanIntf
{
  public:
    bool init(
      const std::string& interface,
      EpollEventLoop* event_loop,
      FrameProcessor frame_processor,
      ErrorProcessor error_processor
    );
    bool deinit();
    bool send_can_frame(const can_frame& frame);

    bool read_nonblocking(const bool discard);

    bool discard_pending_frames();

    bool is_broken();

  private:
    std::string interface_;
    int socket_id_ = -1;
    EpollEventLoop* event_loop_ = nullptr;
    EpollEventLoop::EvtId socket_evt_id_;
    FrameProcessor frame_processor_;
    ErrorProcessor error_processor_;

    bool broken_ = false;

    void on_socket_event(uint32_t mask);
    void process_can_frame(const can_frame& frame)
    {
      frame_processor_(frame);
    }
    void process_error(const int sock_err)
    {
      error_processor_(sock_err);
    }
};

#endif  // SOCKET_CAN_HPP