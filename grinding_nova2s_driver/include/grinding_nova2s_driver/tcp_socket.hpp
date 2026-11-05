// A TCP client socket where every call has a finite timeout.
#ifndef GRINDING_NOVA2S_DRIVER__TCP_SOCKET_HPP_
#define GRINDING_NOVA2S_DRIVER__TCP_SOCKET_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace grinding_nova2s_driver
{

class TcpSocket
{
public:
  enum class Io { kOk, kTimedOut, kClosed, kFailed };

  TcpSocket() = default;
  ~TcpSocket();
  TcpSocket(const TcpSocket &) = delete;
  TcpSocket & operator=(const TcpSocket &) = delete;

  bool connect(const std::string & host, std::uint16_t port, int timeout_ms, std::string * why);
  Io send_all(const std::string & data, int timeout_ms);
  // Reads what is there (at least one byte) within timeout_ms.
  Io receive(std::uint8_t * buffer, std::size_t capacity, std::size_t * received, int timeout_ms);
  void close();
  bool is_open() const {return fd_ >= 0;}

private:
  int fd_ = -1;
};

}  // namespace grinding_nova2s_driver

#endif  // GRINDING_NOVA2S_DRIVER__TCP_SOCKET_HPP_
