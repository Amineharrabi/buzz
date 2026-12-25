// What the drone still has to tell the station, and in which order. The radio loses packets, delays them, and is
// gone behind some walls. Every packet stands on its own, so after a gap everything goes on where it stopped.
//
// The newest status always goes first. Then come the oldest scans that the station has not confirmed, no faster than
// the radio takes them: more at a time while they arrive quickly, fewer as soon as they queue up or get lost.
//
// Both ends choose a random number when they start. So the drone notices a restarted station, which has nothing any more, and
// does not mistake what the station had from an earlier flight for this one.
#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace buzz {

struct OutboxConfig {
  double first_retry_s{1.0};  // a scan without confirmation is sent again after this long, until a round trip has been measured
  double spare_s{0.3};        // after that it is the usual round trip and at least so much more
  double most_retry_s{6.0};
  double queue_s{0.3};        // a round trip that takes so much longer than the shortest one has waited in the radio
  double silent_s{1.5};       // after hearing nothing for so long, only the status goes out, to be found again
  double first_window{4.0};   // unconfirmed scans on their way at once
  double least_window{1.0};
  double most_window{48.0};
  double growth{0.25};        // per round trip
  double shrink{0.7};         // after a loss, but
  double loss_window{4.0};    // not below this: walls lose packets however few there are
  double ease{0.9};           // while packets queue up. That is the sure sign of too many, so then it may go down to the least
  double goodbye_s{120.0};    // after landing, keep offering what is missing for this long before the software may end
};

// What the station says it has, as in interfaces/link.proto.
struct Have {
  std::uint32_t next{0};     // all scans before this one
  std::uint64_t beyond{0};   // and scan next + 1 + i for every bit i that is set
  std::uint32_t station{0};  // chosen by the station when it started
  std::uint32_t drone{0};    // the start of the drone this is about, 0 if the station has not heard it yet
};

class Outbox {
 public:
  explicit Outbox(std::uint32_t own_start, OutboxConfig config = {}) : own_start_(own_start), config_(config), retry_s_(config.first_retry_s), window_(config.first_window) {}

  // Scans are numbered in the order they are added, from 0. All of them are kept: a whole flight is about 1 MB.
  void add_scan(std::string packet) { scans_.push_back({std::move(packet)}); }
  std::uint32_t next_number() const { return static_cast<std::uint32_t>(scans_.size()); }

  // Replaces a status that has not been sent yet, because only the newest counts.
  void set_status(std::string packet) { status_ = std::move(packet); }

  // Returns false if this comes from a station that has been replaced by a restarted one. Then nothing else in the packet counts either.
  bool on_have(double now_s, const Have& have);

  // The packet to send now, or nothing if there is none or the radio has enough to do. The pointer is good until the next call.
  const std::string* next_packet(double now_s);

  bool station_near(double now_s) const { return now_s - heard_s_ < config_.silent_s; }
  std::size_t missing() const { return scans_.size() - confirmed_; }  // scans the station does not have, as far as the drone knows
  double window() const { return window_; }
  double retry_s() const { return retry_s_; }
  double goodbye_s() const { return config_.goodbye_s; }

 private:
  struct Entry {
    std::string packet;
    double sent_s{-1.0};
    std::uint64_t order{0};  // of the last time it was sent
    int times{0};
    bool confirmed{false};
  };
  bool knows(const Have& have);
  void start_over();
  void confirm(std::size_t number, double now_s);
  void measure(double trip_s);
  void adapt(std::size_t news);
  void expire(double now_s);
  void shrink();

  std::uint32_t own_start_;
  OutboxConfig config_;
  std::vector<Entry> scans_;
  std::optional<std::string> status_;
  std::string sending_;
  std::uint32_t station_{0};
  std::vector<std::uint32_t> replaced_;  // earlier starts of the station
  std::size_t first_{0};      // everything before it is confirmed
  std::size_t confirmed_{0};
  double heard_s_{-1e9};
  double trip_s_{-1.0}, spread_s_{0.0};  // a round trip on average, and how much they differ
  double shortest_s_{std::numeric_limits<double>::infinity()};
  double retry_s_;
  double window_;
  bool full_{false};            // the window has held a scan back
  std::uint64_t sends_{0};
  std::uint64_t changed_at_{0};  // sends_ when the window last became smaller
  std::uint64_t newest_confirmed_{0};  // order of the latest packet that is known to have arrived
};

}  // namespace buzz
