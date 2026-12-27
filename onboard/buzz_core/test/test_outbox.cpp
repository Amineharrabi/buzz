#include <gtest/gtest.h>

#include <deque>
#include <map>
#include <random>
#include <set>

#include "buzz/outbox.hpp"

using namespace buzz;

namespace {

constexpr std::uint32_t kDrone = 11, kStation = 22;

// A station behind a radio that sends one packet after the other, delays every one and loses some.
struct Radio {
  Outbox out{kDrone};
  std::uint32_t station{kStation};
  std::set<int> have;
  std::deque<std::pair<double, std::string>> flying;
  std::vector<std::string> order;
  std::mt19937 dice{1};
  double loss{0.0}, delay{0.05}, t{0.0}, answered{0.0};
  int carried{0};
  double packets_per_s{1e9};
  std::size_t queue{16};       // so many packets wait for their turn, the rest is thrown away
  double free_at{0.0};
  double status_every_s{1e9}, status_at{0.0}, latest_status_s{0.0};  // and how old the oldest one was on arrival
  bool up{true};
  std::map<int, int> parts;                             // of each picture that have arrived
  std::uint32_t made{0}, newest_picture{0};
  int complete{0}, parts_each{0};                       // pictures; 0 parts: there is no camera

  void run(double seconds) {
    for (const double end = t + seconds; t < end; t += 0.01) {
      if (t >= status_at + status_every_s) {
        status_at = t;
        out.set_status("s" + std::to_string(t));
      }
      if (parts_each > 0 && out.wants_picture(t)) take_picture();
      while (const std::string* packet = out.next_packet(t)) send(*packet);
      while (!flying.empty() && flying.front().first <= t) {
        const std::string& packet = flying.front().second;
        if (packet[0] == 's') latest_status_s = std::max(latest_status_s, t - std::stod(packet.substr(1)));
        else if (packet[0] == 'p') on_part(std::stoi(packet.substr(1)));
        else have.insert(std::stoi(packet));
        flying.pop_front();
      }
      if (up && t - answered >= 0.1) answer();
    }
  }
  void send(const std::string& packet) {
    order.push_back(packet);
    ++carried;
    if (free_at - t > static_cast<double>(queue) / packets_per_s) return;
    free_at = std::max(free_at, t) + 1.0 / packets_per_s;
    if (up && std::uniform_real_distribution<>(0, 1)(dice) >= loss) flying.emplace_back(free_at + delay, packet);
  }
  void take_picture() {
    ++made;
    out.set_picture(made, std::vector<std::string>(static_cast<std::size_t>(parts_each), "p" + std::to_string(made) + std::string(1194, ' ')), t);
  }
  void on_part(int number) {
    if (++parts[number] < parts_each) return;
    ++complete;
    newest_picture = std::max(newest_picture, static_cast<std::uint32_t>(number));
  }
  void answer() {
    answered = t;
    std::uint32_t next = 0;
    while (have.contains(static_cast<int>(next))) ++next;
    std::uint64_t beyond = 0;
    for (std::uint32_t i = 0; i < 64; ++i) beyond |= std::uint64_t{have.contains(static_cast<int>(next + 1 + i))} << i;
    out.on_have(t, {next, beyond, station, kDrone, newest_picture});
  }
  void add(int from, int to) {
    for (int i = from; i < to; ++i) out.add_scan(std::to_string(i));
  }
};

}  // namespace

TEST(Outbox, TheNewestStatusGoesFirst) {
  Outbox out{kDrone};
  out.on_have(0.0, {0, 0, kStation, kDrone});
  out.add_scan("0");
  out.set_status("s old");
  out.set_status("s new");
  EXPECT_EQ(*out.next_packet(0.0), "s new");
  EXPECT_EQ(*out.next_packet(0.0), "0");
  EXPECT_EQ(out.next_packet(0.0), nullptr);
}

TEST(Outbox, SaysNothingButItsStatusWhileNobodyIsThere) {
  Outbox out{kDrone};
  out.add_scan("0");
  EXPECT_EQ(out.next_packet(0.0), nullptr);
  out.set_status("s");
  EXPECT_EQ(*out.next_packet(0.1), "s");
  out.on_have(0.2, {0, 0, kStation, kDrone});
  EXPECT_EQ(*out.next_packet(0.2), "0");
}

TEST(Outbox, EverythingArrivesOverABadRadio) {
  Radio r;
  r.loss = 0.3;
  r.add(0, 200);
  r.run(40.0);
  EXPECT_EQ(r.have.size(), 200U);
  EXPECT_EQ(r.out.missing(), 0U);
  EXPECT_LT(r.carried, 340);  // 286 are needed at least
}

TEST(Outbox, CarriesOnWhereItStoppedAfterAGap) {
  Radio r;
  r.add(0, 20);
  r.run(3.0);
  ASSERT_EQ(r.have.size(), 20U);
  r.up = false;
  r.add(20, 120);  // a minute behind walls
  r.run(60.0);
  EXPECT_EQ(r.have.size(), 20U);
  const int before = r.carried;
  r.up = true;
  r.run(4.0);
  EXPECT_EQ(r.have.size(), 120U);
  EXPECT_LT(r.carried - before, 130);  // and hardly anything is sent twice
}

TEST(Outbox, DoesNotShoutIntoTheVoid) {
  Radio r;
  r.add(0, 20);
  r.run(3.0);
  r.up = false;
  r.add(20, 120);
  const int before = r.carried;
  r.run(60.0);
  EXPECT_LT(r.carried - before, 30);
}

TEST(Outbox, SendsNoMoreThanTheRadioCanTake) {
  Radio r;
  r.packets_per_s = 10.0;
  r.add(0, 300);
  r.run(40.0);
  EXPECT_EQ(r.have.size(), 300U);
  EXPECT_LT(r.carried, 450);
}

TEST(Outbox, OldScansGoBeforeNewOnes) {
  Radio r;
  r.add(0, 100);
  r.run(5.0);
  for (std::size_t i = 1; i < r.order.size(); ++i) EXPECT_EQ(std::stoi(r.order[i]), std::stoi(r.order[i - 1]) + 1);
}

TEST(Outbox, ARestartedStationGetsEverythingAgain) {
  Radio r;
  r.add(0, 30);
  r.run(4.0);
  ASSERT_EQ(r.out.missing(), 0U);
  r.have.clear();
  r.station = kStation + 1;
  r.run(4.0);
  EXPECT_EQ(r.have.size(), 30U);
  EXPECT_FALSE(r.out.on_have(r.t, {0, 0, kStation, kDrone}));  // a late packet from before
  EXPECT_EQ(r.out.missing(), 0U);
}

TEST(Outbox, WhatTheStationHasFromAnEarlierFlightDoesNotCount) {
  Outbox out{kDrone};
  out.add_scan("0");
  EXPECT_TRUE(out.on_have(0.0, {500, 0, kStation, kDrone - 1}));
  EXPECT_TRUE(out.station_near(0.0));  // but it is there
  EXPECT_EQ(out.missing(), 1U);
  EXPECT_EQ(*out.next_packet(0.0), "0");
}

TEST(Outbox, ASlowRadioIsNotFilledWithRepetitions) {
  Radio r;
  r.packets_per_s = 7.0;  // 64 kbit/s
  r.status_every_s = 0.5;
  r.add(0, 6);
  r.run(3.0);
  r.up = false;
  r.add(6, 46);  // 20 s behind walls
  r.run(20.0);
  r.up = true;
  r.latest_status_s = 0.0;
  const int before = r.carried;
  int at = 46;
  for (int second = 0; second < 25; ++second, at += 2) {  // and it goes on taking pictures
    r.add(at, at + 2);
    r.run(1.0);
  }
  EXPECT_LE(r.out.missing(), 4U);
  EXPECT_LT(r.carried - before - 50, 1.25 * 90);  // 50 of them were the status
  EXPECT_LT(r.latest_status_s, 1.0);
}

TEST(Outbox, ALongDelayIsNoLoss) {
  Radio r;
  r.delay = 1.5;
  r.add(0, 60);
  r.run(60.0);
  EXPECT_EQ(r.have.size(), 60U);
  EXPECT_LT(r.carried, 72);
}

TEST(Outbox, PicturesComeLast) {
  Outbox out{kDrone};
  out.on_have(0.0, {0, 0, kStation, kDrone});
  EXPECT_TRUE(out.wants_picture(0.0));
  out.set_picture(1, {"p1", "p2"}, 0.0);
  out.add_scan("0");
  out.set_status("s");
  EXPECT_EQ(*out.next_packet(0.0), "s");
  EXPECT_EQ(*out.next_packet(0.0), "0");
  EXPECT_EQ(*out.next_packet(0.0), "p1");
}

TEST(Outbox, APictureLeavesRoomBetweenItsParts) {
  Outbox out{kDrone};
  out.on_have(0.0, {0, 0, kStation, kDrone});
  out.set_picture(1, {std::string(1200, 'p'), std::string(1200, 'p')}, 0.0);
  ASSERT_NE(out.next_packet(0.0), nullptr);
  EXPECT_EQ(out.next_packet(0.01), nullptr);  // 1200 bytes at 30 kB/s take 0.04 s
  EXPECT_NE(out.next_packet(0.05), nullptr);
  EXPECT_FALSE(out.wants_picture(0.05));  // nobody knows yet whether it has arrived
  out.on_have(0.2, {0, 0, kStation, kDrone, 1});
  EXPECT_TRUE(out.wants_picture(0.2));
}

TEST(Outbox, ALostPictureIsNotRepeated) {
  Radio r;
  r.parts_each = 6;
  r.loss = 0.1;
  r.run(60.0);
  EXPECT_GT(r.complete, 40);  // about half of them lose a part
  for (const auto& [number, parts] : r.parts) EXPECT_LE(parts, 6) << number;
}

TEST(Outbox, PicturesFollowWhatTheRadioCarries) {
  for (const double packets_per_s : {100.0, 12.0}) {  // 1 Mbit/s, and 115 kbit/s
    Radio r;
    r.packets_per_s = packets_per_s;
    r.status_every_s = 0.5;
    r.parts_each = 6;
    r.run(20.0);  // to find out
    r.latest_status_s = 0.0;
    r.complete = 0;
    for (int second = 0; second < 60; ++second) {
      r.add(2 * second, 2 * second + 2);  // and the scans go on
      r.run(1.0);
    }
    EXPECT_LE(r.out.missing(), 4U) << packets_per_s;
    EXPECT_LT(r.latest_status_s, 0.8) << packets_per_s;
    EXPECT_GT(r.complete, packets_per_s > 50.0 ? 180 : 30) << packets_per_s;
  }
}

TEST(Outbox, NoPicturesWhileScansWaitAfterAGap) {
  Radio r;
  r.packets_per_s = 50.0;
  r.parts_each = 6;
  r.run(5.0);
  r.up = false;
  r.add(0, 60);
  r.run(20.0);
  r.up = true;
  r.order.clear();
  r.run(1.5);
  int scans = 0;
  for (const std::string& packet : r.order) {
    if (packet[0] == 'p') break;
    ++scans;
  }
  EXPECT_GE(scans, 40);
}
