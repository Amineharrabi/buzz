// The last metre home: onto the small ledge in front of the operator's chest, nose towards the operator.
// It comes closer on the line straight out from the chest, stops low above the ledge, and goes down when it is steady.
// Whatever goes wrong, it first moves straight away from the chest. Pure logic: time, state and marker poses go in, setpoints come out.
// Everything is in one frame, that of the state it is given.
#pragma once

#include <deque>
#include <limits>
#include <optional>
#include <string_view>

#include "buzz/dock_estimate.hpp"
#include "buzz/path_follower.hpp"
#include "buzz/pose.hpp"
#include "buzz/tracking_monitor.hpp"
#include "buzz/vehicle_state.hpp"

namespace buzz {

// Where the station believes the empty dock is.
struct DockPlace {
  double time_s{0.0};
  Vec3 position{};       // of the centre of a docked drone
  double yaw{0.0};       // the way the chest faces
  Vec3 velocity{};
  double sigma_m{0.0};
  bool standing{false};  // the operator has stood still for a while
};

enum class DockPhase {
  kApproach,  // to the waiting point in front of the operator
  kSearch,    // look for the markers
  kAlign,     // closer on the line straight out from the chest, with a stop half way
  kAbove,     // over the ledge, waiting for a moment from which it lands right
  kDown,
  kDocked,    // sits. The motors have to stop
  kBackOff,   // straight away from the chest, then try again
  kGaveUp,    // keeps its distance. The caller decides what to do now
};

std::string_view to_string(DockPhase phase);

struct DockConfig {
  DockEstimateConfig estimate{};
  // The way. Distances are from the empty dock, along the line straight out from the chest.
  double wait_m{1.1};              // waiting point. From here the 9 cm marker is 26 pixels wide, and it takes about 25 to read it
  double hold_m{0.5};              // stop here until the markers have been steady for a moment, as in published trials
  double hold_s{1.0};
  double over_m{0.05};             // height over the dock on the way in: below the top of the board, and 2.5 cm clear of the guides
  double above_m{0.04};            // and once it is above the ledge, where it fits between the guides anyway. Lower, the camera sees the small
                                   // markers better, and the last bit is shorter
  double stand_off_m{0.015};       // above the ledge it begins this much further out than the dock. Closer, the wall of air in front of the chest
                                   // begins, and there is less room for a gust
  double creep_speed{0.005};       // and comes in this slowly while it waits for the right moment, m/s
  double aim_out_m{0.002};         // it comes down this much in front of the seat: there is a guide in front, but none towards the chest
  double guide_top_m{0.025};       // below this height over the dock the drone is between the guides of the ledge
  double guide_room_m{0.055};      // if it is this close to the middle
  double press_m{0.15};            // the setpoint never goes further below the dock than this
  // Speeds, in m/s. Its blade tips move at about 77 m/s in hover, and skin is cut from about 60 m/s on.
  double far_speed{0.4};           // to the waiting point, and from there to the stop half way
  double near_speed{0.2};          // closer than that. The published limit for closing in
  double near_braking{0.15};       // m/s^2, to come to rest above the ledge
  double down_speed{0.5};          // onto the ledge. The operator sways on meanwhile, so quick is exact. It is the speed of a fall from 13 mm
  double back_off_speed{0.5};      // away from the chest, on top of the operator's own speed if they follow
  double most_back_off_speed{1.2};
  double correct_speed{0.3};       // of the setpoint, to where the newest pictures show the dock
  double turn_rate{0.8};           // rad/s
  // How the drone flies.
  double lag_s{0.5};               // measured: it follows its setpoints this late
  double position_gain{1.5};       // position_p and velocity_p of config/airframes. With them the drone knows how it should move, and what is
  double speed_gain{3.0};          // left must be pushing it, like the wall of air in front of a chest
  double tilt_s{0.12};             // and attitude_p: so long until it has tilted
  double feel_s{0.15};             // it takes about twice this long to feel a push. Shorter is noise
  double most_lean_m{0.12};        // the setpoint leans against a push by at most this much, away from the chest or to the sides. That holds 5% of the weight
  double most_lean_in_m{0.01};     // and towards the chest
  double stiffer{1.0};             // where it is nearer to the chest than it should be, the setpoint moves out by so many times that much more. In 100 trials
                                   // each: with 2 no better, with 0 a push of 3% of the weight needs 1.45 tries instead of 1.17
  double wall_from_m{0.02};        // nearer than this the wall of air pushes. What pushed a try too near the chest, the next one leans against as soon as
                                   // it gets here, 0.3 s before it could feel it again. With a push of 5% that makes 94% of 58% (simulated)
  double follow{0.3};              // share of the sway the setpoint takes part in. With this lag most of it is over before the drone gets there
  // Coming closer only while it is on the line.
  double funnel_m{0.015};          // allowed error to the side and in height above the ledge
  double funnel_slope{0.1};        // and so much more per metre of distance
  double most_behind_m{0.12};      // the setpoint waits for a drone that is further behind. At 0.2 m/s it lags by 0.1
  double off_line{2.5};            // this many times the allowed error is too much to wait for it to settle
  double align_sigma_m{0.04};      // it comes closer only while the place of the dock is known this well
  double ledge_m{0.13};            // from here on the drone is over the guides, and the place has to be known as well as for going down
  // Going down.
  double go_error_m{0.008};        // it goes when it will be this close to where it aims, at the top of the guides. They catch it within 2.5 cm on all
                                   // four sides
  double go_sigma_m{0.006};        // the place of the dock has to be known this well in the newest picture. With good ones it is 2 to 3 mm. What the
                                   // operator will do until the touchdown is not in it: that never gets better, so waiting for it would not end
  double go_height_m{0.012};       // off the height above the ledge
  double drift_memory_s{0.3};      // (assumed) its own small movements keep going the same way for so long
  // Where it will be over the dock 0.2 s from now, once it is between the guides: the way it moved since swing_s ago times swing_lately, less the way
  // since twice as long ago times swing_before, and swing_to_setpoint of the way to its setpoint. Its own speed is no help, that is off by 6 cm/s here
  // while it swings at 10. From 156 flights in the full simulator (docs/decisions.md D83)
  double swing_s{0.12};
  double swing_lately{1.63};
  double swing_before{0.49};
  double swing_to_setpoint{0.24};
  double off_ledge_m{0.03};        // on the way down it turns back only if it will miss by more than this
  double no_return_m{0.03};        // and below this height not at all: it would hit the guides, and the motors stop sooner on the ledge
  double touch_m{0.004};           // this close to its place it sits
  double seated_m{0.012};          // or this close, if it does not sink any more. Higher up it stands on the rim of the guides
  double stalled_s{0.15};          // that is, for so long
  double missed_m{0.04};           // lower than the dock by this much, it is beside the ledge
  // What must not happen.
  double fresh_s{0.35};            // wait if the newest picture of a marker is older than this. They come every 0.1 s, up to 0.1 s late
  double lost_s{0.8};              // and leave if it is older than this
  double blind_s{0.7};             // so long it goes on without vision while it sees the markers: the autopilot adds up what its motion sensor feels, and that is
                                   // a centimetre or two off by then. Going down takes 0.3 s. In front of a chest vision is often gone for a moment
  double afar_m{0.65};             // further out than this, a dock that seems to jump is only the drone's own position being corrected. It takes the new place
  double moving_speed{0.15};       // m/s. A dock this fast is on somebody who walks. Sway reaches about 0.1
  double moved_m{0.16};            // or one this far from where it has been in the last seconds. In the full simulator the drone's own position slides by up to
                                   // 10 cm in that time, with the little there is to see in front of a chest. Somebody who walks is faster than moving_speed
  double rest_memory_s{3.0};
  double turned_rad{0.35};         // the station says the operator has turned this far since the drone began to come closer
  double jump_m{0.06};             // a step in the position estimate that no movement explains
  double jump_rad{0.1};
  double too_near_m{0.028};        // closer to the chest than the dock by this much it leaves. The guards are then 3 cm from the board
  // Patience.
  double arrive_m{0.12};
  double approach_s{20.0};
  double search_s{8.0};
  double search_dwell_s{2.0};      // at each of the places it looks from
  double search_nearer_m{0.25};
  double search_aside_m{0.3};
  double align_s{20.0};
  double above_s{10.0};
  double down_s{0.6};              // simulated it takes half of this. Longer means that it stands on the rim of the guides, or that the dock is moving off
                                   // below it. In the full simulator it has never been measured
  double ready_s{0.5};             // after backing off, everything has to be fine for so long before the next try
  double not_ready_s{10.0};        // gives up if it does not get fine
  double walks_on_s{1.0};          // and so soon after it began to back off if the operator walks. Whoever follows them has to start before they are far away
  int max_tries{3};                // as in published trials
};

struct DockCommand {
  DockPhase phase{DockPhase::kGaveUp};
  Reference reference{};
  bool request_land{false};  // it sits: stop the motors at once
};

class Docking {
 public:
  explicit Docking(DockConfig config = {});

  // Begin, from about a metre in front of the dock with nothing in between. Can be called again after it gave up.
  // wait_m: how far out there is room to wait, if that is less than the config wants. It knows no map and never goes further out.
  void start(const DockPlace& place, const VehicleState& state, double wait_m = std::numeric_limits<double>::infinity());
  // Any marker of the board. state: the newest one, or the one at the time of the picture. The drone remembers where it was.
  void see(const MarkerSeen& marker, const VehicleState& state);
  // From the station. If that stops coming, the drone goes by the markers alone.
  void update_place(const DockPlace& place);
  // Something outside, like the battery, wants this to end: back off, and give up at a distance without another try. Does nothing once the
  // drone is about to sit, because that takes less time than leaving.
  void leave(std::string_view reason);
  // Call at a steady rate, 20 times a second or more.
  DockCommand update(const VehicleState& state, Trust trust);

  DockPhase phase() const { return phase_; }
  int tries() const { return tries_; }                 // times it came closer, or looked for the markers in vain
  std::string_view reason() const { return reason_; }  // why it last backed off
  // Where the drone is in the dock's frame, as far as it knows.
  Vec3 offset() const { return to_dock(dock_, state_.position); }
  // The same for the setpoint, and how well the place of the dock is known. For the log.
  Vec3 wanted() const { return to_dock(dock_, reference_.position); }
  double sigma_m() const { return estimate_.sigma_m(); }
  bool sees_dock() const { return estimate_.found() && marker_age() < config_.fresh_s; }

 private:
  void enter(DockPhase phase);
  double in_phase() const { return now_ - phase_start_; }
  double marker_age() const { return now_ - estimate_.last_seen_s(); }
  bool usable() const {
    const bool bridged = near() && marker_age() < config_.fresh_s && now_ - trusted_s_ < config_.blind_s;
    return state_.estimate_valid && is_finite(state_.position) && is_finite(state_.velocity) && (trust_ != Trust::kLost || bridged);
  }
  bool near() const { return phase_ == DockPhase::kAlign || phase_ == DockPhase::kAbove || phase_ == DockPhase::kDown; }
  bool no_return() const { return phase_ == DockPhase::kDown && offset().z < config_.no_return_m; }
  bool notice_jump(const VehicleState& state);
  DockFix where_is_dock() const;
  bool walks_on() const;
  std::string_view danger() const;
  Vec3 error_after(double seconds) const;
  void remember_offset();
  Vec3 offset_before(double seconds) const;
  std::optional<Vec3> swings_to() const;
  bool on_line(double out, double factor) const;
  bool lands_right() const;
  void begin_try();
  void back_off(std::string_view reason, double to_m);
  void step_approach(double dt);
  void step_search(double dt);
  void step_align(double dt);
  void step_above(double dt);
  void step_down(double dt);
  void step_back_off(double dt);
  bool keep_away(double dt, double distance_m);
  void watch_rest(double dt);
  void feel_push(double dt);
  Vec3 lean() const;
  void go_far(double dt, const Vec3& place);
  void go_near(double dt, const Vec3& place, const Vec3& velocity);
  void move_reference(double dt, const Vec3& target, const Vec3& velocity, double speed);
  void face(double dt, double yaw);

  DockConfig config_;
  DockEstimate estimate_;
  PoseHistory history_{};
  DockPhase phase_{DockPhase::kGaveUp};
  std::optional<DockPlace> place_{};
  DockFix from_place_{};       // what the markers say on top of what the station says
  DockFix dock_{};             // best knowledge at this moment
  VehicleState state_{};
  Trust trust_{Trust::kLost};
  Reference reference_{};
  std::string_view reason_{};
  double now_{0.0};
  double trusted_s_{-1e9};     // when vision was last there
  double phase_start_{0.0};
  double jumped_s_{-1e9};
  bool jumped_{false};
  int breaks_{0};
  int tries_{0};
  double out_{0.0};            // of the setpoint, in front of the dock
  double up_{0.0};             // and above it
  bool closing_{false};        // past the stop half way
  double steady_since_{-1.0};
  double sinking_s_{0.0};      // when it last went down
  std::deque<std::pair<double, Vec3>> been_{};  // where it was over the dock in the last moments, and when
  double ready_since_{-1.0};
  double wait_m_{0.0};         // how far out it waits this time
  double back_to_m_{0.0};
  Vec3 thrust_{};              // level acceleration the autopilot should be making
  Vec3 own_speed_{};           // the speed that this and the push should give
  Vec3 push_{};                // level acceleration that nothing explains
  double felt_wall_{0.0};      // the strongest one towards the chest so far
  double wall_{0.0};           // and so much it leans against in advance, once a try has ended too near the chest
  Vec3 rest_{};                // where the dock has been in the last seconds
  double yaw_at_start_{0.0};   // of the operator, by the station
};

}  // namespace buzz
