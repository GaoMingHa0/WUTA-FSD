#pragma once

#include <string>

#include "can_interface/can_frame.hpp"

namespace can_interface
{

class CanSocket
{
public:
  CanSocket() = default;
  ~CanSocket();

  bool open(const std::string & device);
  void close();

  bool send(const CanFrame & frame);

  bool receive(CanFrame & frame);

  bool isOpen() const { return sock_ >= 0; }

private:
  int sock_{-1};
};

}  // namespace can_interface
