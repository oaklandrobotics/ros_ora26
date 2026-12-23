#include "../../include/can/socket_can.hpp"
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

bool SocketCanIntf::init(
  const std::string& interface,
  EpollEventLoop* event_loop,
  FrameProcessor frame_processor,
  ErrorProcessor error_processor
)
{
  broken_ = false;
  interface_ = interface;
  event_loop_ = event_loop;
  frame_processor_ = std::move(frame_processor);
  error_processor_ = std::move(error_processor);
  socket_id_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (socket_id_ == -1)
  {
    std::cerr << "Failed to create socket" << std::endl;
    return false;
  }

  struct ifreq ifr;
  std::strcpy(ifr.ifr_name, interface_.c_str());
  if (ioctl(socket_id_, SIOCGIFINDEX, &ifr) == -1)
  {
    std::cerr << "Failed to get interface index" << std::endl;
    close(socket_id_);
    socket_id_ = -1;
    return false;
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(socket_id_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == -1)
  {
    std::cerr << "Failed to bind socket" << std::endl;
    close(socket_id_);
    socket_id_ = -1;
    return false;
  }

  struct msghdr message = {
                            .msg_name = nullptr,
                            .msg_namelen = 0,
                            .msg_iov = nullptr,
                            .msg_iovlen = 0,
                            .msg_control = nullptr,
                            .msg_controllen = 0,
                            .msg_flags = 0
                          };

  int retcode = recvmsg(socket_id_, &message, 0);
  if (retcode < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
  {
    close(socket_id_);
    socket_id_ = -1;
    return false;
  }

  if (!event_loop_->register_event(&socket_evt_id_, socket_id_, EPOLLIN, [this](uint32_t mask) { on_socket_event(mask); }))
  {
    std::cerr << "Failed to register socket with event loop" << std::endl;
    close(socket_id_);
    socket_id_ = -1;
    return false;
  }

  return true;
}

bool SocketCanIntf::deinit()
{
  bool close_success = true;
  broken_ = true;

  // Event will deregister if it exists in the event_loop_
  if (socket_evt_id_ != nullptr)
  {
    if (event_loop_ != nullptr)
    {
      if (event_loop_->deregister_event(socket_evt_id_))
      {
        socket_evt_id_ = nullptr;
      }
      else
      {
        return false;
      }
    }
    else
    {
      std::cerr << "Ownership violation in socket";
      return false;
    }
  }
  event_loop_ = nullptr;

  if (socket_id_ != -1)
  {
    close_success = close(socket_id_) == 0;
    if (!close_success)
    {
      const auto err = errno;
      std::cerr << "Error (" << std::to_string(err) << ") occurred when closing socket: " << std::strerror(err);
    }
  }

  socket_id_ = -1;
  frame_processor_ = nullptr;
  error_processor_ = nullptr;

  return close_success;
}

bool SocketCanIntf::send_can_frame(const can_frame& frame)
{
  ssize_t nbytes = write(socket_id_, &frame, sizeof(frame));
  if (nbytes == -1)
  {
    std::cerr << "Failed to send CAN frame" << std::endl;
    return false;
  }

  return true;
}

void SocketCanIntf::on_socket_event(uint32_t mask)
{
  if (mask & EPOLLERR)
  {
    int sock_err = 0;
    socklen_t len = sizeof(sock_err);
    if (getsockopt(socket_id_, SOL_SOCKET, SO_ERROR, &sock_err, &len) == 0 && sock_err != 0) {
      broken_ = true;
      process_error(sock_err);
      return;
    }
  }
  if (mask & EPOLLHUP)
  {
    std::cerr << "Hang up happened on the associated file descriptor." << std::endl;
    return;
  }
  if (mask & EPOLLIN)
  {
    while (!broken_ && !event_loop_->stop_requested() && read_nonblocking(false));
  }
  if (mask & ~(EPOLLIN | EPOLLERR | EPOLLHUP))
  {
    std::cerr << "Unexpected socket flag: " << mask << std::endl;
    return;
  }
  return;
}

bool SocketCanIntf::read_nonblocking(const bool discard)
{
  struct can_frame frame;
  struct cmsghdr ctrlmsg;

  struct iovec vec = {.iov_base = &frame, .iov_len = sizeof(frame)};
  struct msghdr message = {
                            .msg_name = nullptr,
                            .msg_namelen = 0,
                            .msg_iov = &vec, 
                            .msg_iovlen = 1,
                            .msg_control = &ctrlmsg,
                            .msg_controllen = sizeof(ctrlmsg),
                            .msg_flags = 0
                          };

  ssize_t n_received = recvmsg(socket_id_, &message, MSG_DONTWAIT);
  if (n_received < 0)
  {
    if (errno == EAGAIN || errno == EWOULDBLOCK)
    {
        // std::cerr << "no message received" << std::endl;
        return false;
    }
    else
    {
        std::cerr << "Socket read failed: " << std::endl;
        return false;
    }
  }

  if (n_received < static_cast<ssize_t>(sizeof(struct can_frame)))
  {
    std::cerr << "invalid message length " << n_received << std::endl;
    return true;
  }

  if (!discard)
  {
    process_can_frame(frame);
  }
  return true;
}

bool SocketCanIntf::discard_pending_frames()
{
  while (!broken_ && !event_loop_->stop_requested() && read_nonblocking(true));

  return true;
}

bool SocketCanIntf::is_broken()
{
  return broken_;
}
