// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without modification, are permitted
// provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions
//    and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice, this list
//    of conditions and the following disclaimer in the documentation and/or other materials
//    provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its contributors may be used
//    to endorse or promote products derived from this software without specific prior
//    written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
// IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
// FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
// WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// -*- mode:c++; fill-column: 100; -*-

#include "vesc_driver/vesc_interface.h"

#include <algorithm>
#include <cassert>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <io_context/io_context.hpp>
#include <serial_driver/serial_driver.hpp>

#include "vesc_driver/vesc_packet_factory.h"

namespace vesc_driver
{

class VescInterface::Impl
{
public:
  Impl()
  : io_context_(1),
    serial_driver_(io_context_),
    rx_buffer_()
  {}

  void receiveCallback(std::vector<uint8_t> & data, const size_t & bytes_transferred);
  void processBuffer();

  drivers::common::IoContext io_context_;
  drivers::serial_driver::SerialDriver serial_driver_;
  std::shared_ptr<drivers::serial_driver::SerialPort> serial_port_;
  PacketHandlerFunction packet_handler_;
  ErrorHandlerFunction error_handler_;
  Buffer rx_buffer_;
};

void VescInterface::Impl::receiveCallback(
  std::vector<uint8_t> & data, const size_t & bytes_transferred)
{
  rx_buffer_.insert(rx_buffer_.end(), data.begin(), data.begin() + bytes_transferred);
  processBuffer();
}

void VescInterface::Impl::processBuffer()
{
  int bytes_needed = VescFrame::VESC_MIN_FRAME_SIZE;
  if (!rx_buffer_.empty())
  {
    Buffer::iterator iter(rx_buffer_.begin());
    Buffer::iterator iter_begin(rx_buffer_.begin());
    while (iter != rx_buffer_.end())
    {
      if (VescFrame::VESC_SOF_VAL_SMALL_FRAME == *iter ||
        VescFrame::VESC_SOF_VAL_LARGE_FRAME == *iter)
      {
        std::string error;
        VescPacketConstPtr packet =
          VescPacketFactory::createPacket(iter, rx_buffer_.end(), &bytes_needed, &error);
        if (packet)
        {
          if (std::distance(iter_begin, iter) > 0)
          {
            std::ostringstream ss;
            ss << "Out-of-sync with VESC, unknown data leading valid frame. Discarding "
               << std::distance(iter_begin, iter) << " bytes.";
            error_handler_(ss.str());
          }
          if (packet_handler_) {
            packet_handler_(packet);
          }
          iter = iter + packet->frame().size();
          iter_begin = iter;
          continue;
        } else if (bytes_needed > 0) {
          break;
        } else {
          if (error_handler_) {
            error_handler_(error);
          }
        }
      }

      ++iter;
    }

    if (iter == rx_buffer_.end()) {
      bytes_needed = VescFrame::VESC_MIN_FRAME_SIZE;
    }

    if (std::distance(iter_begin, iter) > 0)
    {
      std::ostringstream ss;
      ss << "Out-of-sync with VESC, discarding " << std::distance(iter_begin, iter) << " bytes.";
      if (error_handler_) {
        error_handler_(ss.str());
      }
    }
    rx_buffer_.erase(rx_buffer_.begin(), iter);
  }
}

VescInterface::VescInterface(const std::string& port,
                             const PacketHandlerFunction& packet_handler,
                             const ErrorHandlerFunction& error_handler) :
  impl_(new Impl())
{
  setPacketHandler(packet_handler);
  setErrorHandler(error_handler);
  // attempt to conect if the port is specified
  if (!port.empty())
    connect(port);
}

VescInterface::~VescInterface()
{
  disconnect();
}

void VescInterface::setPacketHandler(const PacketHandlerFunction& handler)
{
  // todo - definately need mutex
  impl_->packet_handler_ = handler;
}

void VescInterface::setErrorHandler(const ErrorHandlerFunction& handler)
{
  // todo - definately need mutex
  impl_->error_handler_ = handler;
}

void VescInterface::connect(const std::string& port)
{
  // todo - mutex?

  if (isConnected())
  {
    throw SerialException("Already connected to serial port.");
  }

  // connect to serial port
  try
  {
    const auto config = drivers::serial_driver::SerialPortConfig(
      115200, drivers::serial_driver::FlowControl::NONE,
      drivers::serial_driver::Parity::NONE, drivers::serial_driver::StopBits::ONE);
    impl_->serial_driver_.init_port(port, config);
    impl_->serial_port_ = impl_->serial_driver_.port();
    impl_->serial_port_->open();
    impl_->serial_port_->async_receive(
      std::bind(&VescInterface::Impl::receiveCallback, impl_.get(), std::placeholders::_1,
      std::placeholders::_2));
  }
  catch (const std::exception& e)
  {
    std::stringstream ss;
    ss << "Failed to open the serial port to the VESC. " << e.what();
    throw SerialException(ss.str().c_str());
  }
}

void VescInterface::disconnect()
{
  if (isConnected())
  {
    impl_->serial_port_->close();
    impl_->serial_port_.reset();
    impl_->rx_buffer_.clear();
  }
}

bool VescInterface::isConnected() const
{
  return impl_->serial_port_ && impl_->serial_port_->is_open();
}

void VescInterface::send(const VescPacket& packet)
{
  const size_t written = impl_->serial_port_->send(packet.frame());
  if (written != packet.frame().size())
  {
    std::stringstream ss;
    ss << "Wrote " << written << " bytes, expected " << packet.frame().size() << ".";
    throw SerialException(ss.str().c_str());
  }
}

void VescInterface::requestFWVersion()
{
  send(VescPacketRequestFWVersion());
}

void VescInterface::requestState()
{
  send(VescPacketRequestValues());
}

void VescInterface::setDutyCycle(double duty_cycle)
{
  send(VescPacketSetDuty(duty_cycle));
}

void VescInterface::setCurrent(double current)
{
  send(VescPacketSetCurrent(current));
}

void VescInterface::setBrake(double brake)
{
  send(VescPacketSetCurrentBrake(brake));
}

void VescInterface::setSpeed(double speed)
{
  send(VescPacketSetRPM(speed));
}

void VescInterface::setPosition(double position)
{
  send(VescPacketSetPos(position));
}

void VescInterface::setServo(double servo)
{
  send(VescPacketSetServoPos(servo));
}

}  // namespace vesc_driver
