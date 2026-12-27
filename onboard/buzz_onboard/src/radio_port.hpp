// The drone's end of the radio link: one UDP socket. It sends what the outbox wants sent and passes on what the station says.
// Has its own thread, so the flight never waits for it.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include "buzz/outbox.hpp"

namespace buzz_onboard {

// A packet from the station: what it has, and what it wants. The second part only counts if the packet is not an old one.
struct Heard {
  buzz::Have have{};
  std::function<void()> carry_out{};
};

class RadioPort {
 public:
  // read is called on another thread with every packet. It returns nothing if the packet makes no sense.
  RadioPort(std::uint16_t port, std::uint32_t own_start, buzz::OutboxConfig config, std::function<std::optional<Heard>(const std::string&)> read)
      : read_(std::move(read)), outbox_(own_start, config) {
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(port);
    if (socket_ < 0 || ::bind(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof address) != 0) {
      if (socket_ >= 0) ::close(socket_);
      throw std::runtime_error("cannot use port " + std::to_string(port));
    }
    worker_ = std::thread([this] { run(); });
  }
  RadioPort(const RadioPort&) = delete;
  RadioPort& operator=(const RadioPort&) = delete;

  // The drone may have landed behind a wall or during a dropout. So it keeps offering what the station does not have yet.
  ~RadioPort() {
    const double until = now() + outbox_.goodbye_s();
    while (now() < until && unfinished()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    stop_ = true;
    worker_.join();
    ::close(socket_);
  }

  // make gets the number of the scan and returns the packet.
  void add_scan(const std::function<std::string(std::uint32_t)>& make) {
    const std::lock_guard lock(mutex_);
    outbox_.add_scan(make(outbox_.next_number()));
  }
  // Whether the station would get a new picture at once, and how much room there is for pictures, in bytes per second.
  std::optional<double> room_for_picture() {
    const std::lock_guard lock(mutex_);
    return outbox_.wants_picture(now()) ? std::optional<double>(outbox_.picture_rate()) : std::nullopt;
  }
  void set_picture(std::uint32_t number, std::vector<std::string> packets) {
    const std::lock_guard lock(mutex_);
    outbox_.set_picture(number, std::move(packets), now());
  }
  void set_status(std::string packet) {
    const std::lock_guard lock(mutex_);
    outbox_.set_status(std::move(packet));
  }

 private:
  static constexpr int kPollMs = 5;

  // A simulation that runs slower than life slows this clock down as well, so waiting times keep their meaning. On the drone BUZZ_PACE is not set.
  static double now() {
    static const double pace = [] {
      const char* set = std::getenv("BUZZ_PACE");
      return set == nullptr ? 1.0 : std::atof(set);
    }();
    return pace * std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool unfinished() {
    const std::lock_guard lock(mutex_);
    return outbox_.missing() > 0;
  }

  void run() {
    while (!stop_) {
      pollfd waiting{socket_, POLLIN, 0};
      if (::poll(&waiting, 1, kPollMs) > 0) receive();
      if (station_) send();
    }
  }

  void receive() {
    std::string packet(kLongest, '\0');
    sockaddr_in from{};
    socklen_t size = sizeof from;
    const auto n = ::recvfrom(socket_, packet.data(), packet.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &size);
    if (n <= 0) return;
    packet.resize(static_cast<std::size_t>(n));
    const auto heard = read_(packet);
    if (!heard) return;
    {
      const std::lock_guard lock(mutex_);
      if (!outbox_.on_have(now(), heard->have)) return;
    }
    station_ = from;  // it may have moved to another address
    heard->carry_out();
  }

  void send() {
    while (true) {
      std::string packet;
      {
        const std::lock_guard lock(mutex_);
        const std::string* next = outbox_.next_packet(now());
        if (next == nullptr) return;
        packet = *next;
      }
      ::sendto(socket_, packet.data(), packet.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&*station_), sizeof *station_);
    }
  }

  static constexpr std::size_t kLongest = 4096;
  std::function<std::optional<Heard>(const std::string&)> read_;
  int socket_{-1};
  std::optional<sockaddr_in> station_;  // where the last packet that made sense came from
  std::atomic<bool> stop_{false};
  std::mutex mutex_;
  buzz::Outbox outbox_;
  std::thread worker_;
};

}  // namespace buzz_onboard
