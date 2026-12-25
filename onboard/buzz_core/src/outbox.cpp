#include "buzz/outbox.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {

// A late packet from before the restart must not bring the old station back.
bool Outbox::knows(const Have& have) {
  constexpr std::size_t kRemembered = 32;
  if (have.station == station_) return true;
  if (std::find(replaced_.begin(), replaced_.end(), have.station) != replaced_.end()) return false;
  if (station_ != 0) {
    if (replaced_.size() == kRemembered) replaced_.erase(replaced_.begin());
    replaced_.push_back(station_);
    start_over();
  }
  station_ = have.station;
  return true;
}

void Outbox::start_over() {
  for (Entry& scan : scans_) {
    scan.confirmed = false;
    scan.sent_s = -1.0;
  }
  first_ = confirmed_ = 0;
}

bool Outbox::on_have(double now_s, const Have& have) {
  if (!knows(have)) return false;
  heard_s_ = now_s;
  if (have.drone != own_start_) return true;  // it has not heard this start of the drone yet
  const std::size_t before = confirmed_;
  for (std::size_t i = first_; i < std::min<std::size_t>(have.next, scans_.size()); ++i) confirm(i, now_s);
  for (std::size_t bit = 0; bit < 64; ++bit) {
    if ((have.beyond >> bit) & 1U) confirm(std::size_t{have.next} + 1 + bit, now_s);
  }
  while (first_ < scans_.size() && scans_[first_].confirmed) ++first_;
  adapt(confirmed_ - before);
  return true;
}

void Outbox::confirm(std::size_t number, double now_s) {
  if (number >= scans_.size() || scans_[number].confirmed) return;
  Entry& scan = scans_[number];
  scan.confirmed = true;
  ++confirmed_;
  newest_confirmed_ = std::max(newest_confirmed_, scan.order);
  if (scan.times == 1 && scan.sent_s >= 0.0) measure(now_s - scan.sent_s);  // of a repeated one nobody knows which has arrived
}

// As TCP does it, see RFC 6298.
void Outbox::measure(double trip_s) {
  if (trip_s_ < 0.0) {
    trip_s_ = trip_s;
    spread_s_ = trip_s / 2;
  } else {
    spread_s_ += (std::abs(trip_s - trip_s_) - spread_s_) / 4;
    trip_s_ += (trip_s - trip_s_) / 8;
  }
  shortest_s_ = std::min(shortest_s_, trip_s);
  retry_s_ = std::min(trip_s_ + std::max(config_.spare_s, 4 * spread_s_), config_.most_retry_s);
}

void Outbox::shrink() {
  window_ = std::max(std::min(window_, config_.loss_window), window_ * config_.shrink);
  changed_at_ = sends_;  // what was sent before this moment says nothing about the smaller window
}

// A scan that was sent before one that has arrived, and has not arrived itself, is lost. Packets rarely overtake each other by much.
void Outbox::adapt(std::size_t news) {
  constexpr std::uint64_t kOvertaken = 3;
  bool lost = false, too_much = false;
  for (std::size_t i = first_; i < scans_.size(); ++i) {
    Entry& scan = scans_[i];
    if (scan.confirmed || scan.sent_s < 0.0 || scan.order + kOvertaken > newest_confirmed_) continue;
    scan.sent_s = -1.0;  // again, without waiting for the time to run out
    lost = true;
    too_much = too_much || scan.order > changed_at_;
  }
  if (too_much) {
    shrink();
  } else if (lost || news == 0) {
    return;
  } else if (trip_s_ > shortest_s_ + config_.queue_s) {
    // The status waits in the same queue, so it must not become long.
    if (newest_confirmed_ <= changed_at_) return;
    window_ = std::max(config_.least_window, window_ * config_.ease);
    changed_at_ = sends_;
  } else if (full_) {
    window_ = std::min(config_.most_window, window_ + config_.growth * static_cast<double>(news) / window_);
    full_ = false;
  }
}

void Outbox::expire(double now_s) {
  bool too_much = false;
  for (std::size_t i = first_; i < scans_.size(); ++i) {
    Entry& scan = scans_[i];
    if (scan.confirmed || scan.sent_s < 0.0 || now_s - scan.sent_s < retry_s_) continue;
    scan.sent_s = -1.0;
    too_much = too_much || scan.order > changed_at_;
  }
  if (!too_much) return;
  shrink();
  retry_s_ = std::min(config_.most_retry_s, 2 * retry_s_);  // perhaps it only takes longer than it used to
}

const std::string* Outbox::next_packet(double now_s) {
  expire(now_s);
  if (status_) {
    sending_ = std::move(*status_);
    status_.reset();
    return &sending_;
  }
  if (!station_near(now_s)) return nullptr;
  double on_the_way = 0.0;
  Entry* chosen = nullptr;
  for (std::size_t i = first_; i < scans_.size() && on_the_way < window_; ++i) {
    Entry& scan = scans_[i];
    if (scan.confirmed) continue;
    if (scan.sent_s >= 0.0) on_the_way += 1.0;
    else if (chosen == nullptr) chosen = &scan;
  }
  if (on_the_way >= window_) {
    full_ = full_ || chosen != nullptr || scans_.back().times == 0;
    return nullptr;
  }
  if (chosen == nullptr) return nullptr;
  chosen->sent_s = now_s;
  chosen->order = ++sends_;
  ++chosen->times;
  return &chosen->packet;
}

}  // namespace buzz
