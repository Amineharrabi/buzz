// Offers the drone's messages to the station over TCP, and passes on what the station says. The flight never waits for it.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace buzz_onboard {

// Every message is preceded by its length as 4 bytes, lowest first.
inline std::string framed(const std::string& message) {
  const auto n = static_cast<std::uint32_t>(message.size());
  std::string out;
  for (int shift = 0; shift < 32; shift += 8) out.push_back(static_cast<char>((n >> shift) & 0xFFU));
  return out + message;
}

// Keeps every scan of the flight, a few MB, so a station that connects late or again gets all of them.
// Of the status only the newest counts.
class LinkServer {
 public:
  // heard is called on another thread with every message from the station.
  LinkServer(std::uint16_t port, std::function<void(const std::string&)> heard) : heard_(std::move(heard)) {
    listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
    const int yes = 1;
    ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(port);
    if (::bind(listener_, reinterpret_cast<const sockaddr*>(&address), sizeof address) != 0 || ::listen(listener_, 1) != 0) {
      ::close(listener_);
      throw std::runtime_error("cannot listen on port " + std::to_string(port));
    }
    worker_ = std::thread([this] { serve(); });
  }
  LinkServer(const LinkServer&) = delete;
  LinkServer& operator=(const LinkServer&) = delete;

  // Gives a connected station a moment to receive the rest.
  ~LinkServer() {
    {
      std::unique_lock lock(mutex_);
      changed_.wait_for(lock, std::chrono::seconds(1), [this] { return !connected_ || (sent_ == scans_.size() && status_.empty()); });
      stop_ = true;
    }
    changed_.notify_all();
    worker_.join();
    ::close(listener_);
  }

  void add_scan(std::string frame) {
    { std::lock_guard lock(mutex_); scans_.push_back(std::move(frame)); }
    changed_.notify_all();
  }
  void set_status(std::string frame) {
    { std::lock_guard lock(mutex_); status_ = std::move(frame); }
    changed_.notify_all();
  }

 private:
  void serve() {
    while (!stop_) {
      pollfd waiting{listener_, POLLIN, 0};
      if (::poll(&waiting, 1, 200) <= 0) continue;
      const int station = ::accept(listener_, nullptr, nullptr);
      if (station < 0) continue;
      const int yes = 1;
      ::setsockopt(station, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof yes);
      const timeval patience{2, 0};
      ::setsockopt(station, SOL_SOCKET, SO_SNDTIMEO, &patience, sizeof patience);
      { std::lock_guard lock(mutex_); connected_ = true; sent_ = 0; }
      std::atomic<bool> gone{false};
      std::thread reader([&] { listen_to(station); gone = true; });
      while (!stop_ && !gone && send_next(station)) {}
      ::shutdown(station, SHUT_RDWR);  // which also ends the reader
      reader.join();
      { std::lock_guard lock(mutex_); connected_ = false; }
      ::close(station);
    }
  }

  // The status goes first, then the oldest scan that is still missing. False if the station is gone.
  bool send_next(int station) {
    std::string status, scan;
    {
      std::unique_lock lock(mutex_);
      changed_.wait_for(lock, std::chrono::milliseconds(200), [this] { return stop_ || !status_.empty() || sent_ < scans_.size(); });
      status.swap(status_);
      if (sent_ < scans_.size()) scan = scans_[sent_];
    }
    if (!send_all(station, status) || !send_all(station, scan)) return false;
    if (!scan.empty()) {
      { std::lock_guard lock(mutex_); ++sent_; }
      changed_.notify_all();
    }
    return true;
  }

  // Until the station is gone or talks nonsense.
  void listen_to(int station) {
    constexpr std::uint32_t kLongest = 4096;
    std::string size(4, '\0'), message;
    while (receive(station, size)) {
      std::uint32_t n = 0;
      for (std::size_t i = 0; i < 4; ++i) n |= static_cast<std::uint32_t>(static_cast<unsigned char>(size[i])) << (8 * i);
      if (n > kLongest) return;
      message.resize(n);
      if (!receive(station, message)) return;
      heard_(message);
    }
  }

  static bool receive(int station, std::string& into) {
    std::size_t done = 0;
    while (done < into.size()) {
      const auto n = ::recv(station, into.data() + done, into.size() - done, 0);
      if (n <= 0) return false;
      done += static_cast<std::size_t>(n);
    }
    return true;
  }

  static bool send_all(int station, const std::string& data) {
    std::size_t done = 0;
    while (done < data.size()) {
      const auto n = ::send(station, data.data() + done, data.size() - done, MSG_NOSIGNAL);
      if (n <= 0) return false;
      done += static_cast<std::size_t>(n);
    }
    return true;
  }

  std::function<void(const std::string&)> heard_;
  int listener_{-1};
  std::atomic<bool> stop_{false};
  bool connected_{false};
  std::size_t sent_{0};
  std::vector<std::string> scans_;
  std::string status_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::thread worker_;
};

}  // namespace buzz_onboard
