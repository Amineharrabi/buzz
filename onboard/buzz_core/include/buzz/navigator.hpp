// The drone's own pilot. It takes off, flies to goals around obstacles, and gets itself home or down
// when something goes wrong. It needs no radio link and has the final say over every request.
// Pure logic: time, state and depth pictures go in, commands come out.
#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include "buzz/docking.hpp"
#include "buzz/energy.hpp"
#include "buzz/flown_web.hpp"
#include "buzz/map_matcher.hpp"
#include "buzz/meeting.hpp"
#include "buzz/path_follower.hpp"
#include "buzz/glass_finder.hpp"
#include "buzz/planner.hpp"
#include "buzz/pose.hpp"
#include "buzz/tracking_monitor.hpp"
#include "buzz/trail.hpp"
#include "buzz/vehicle_state.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

enum class NavPhase {
  kWaitEstimate,  // on the ground, position not trusted yet
  kArming,
  kClimbing,
  kIdle,          // hovering, ready for a goal
  kGoing,         // flying to a goal
  kReturning,     // flying home
  kFollowing,     // near the operator, or where they should be: keeps its distance until they stand still
  kDocking,       // the last metre, see docking.hpp
  kHolding,       // vision lost: stop, lamp on, wait a moment for it to come back
  kBackingOut,    // slowly back along the trail to where vision was good
  kLanding,
  kDone,
  kAborted,
};

std::string_view to_string(NavPhase phase);

enum class GoalResult { kNone, kActive, kReached, kUnreachable, kInterrupted };

std::string_view to_string(GoalResult result);

// Why the drone is on its way home. The later ones outrank the earlier ones.
enum class HomeCause {
  kNone,
  kAsked,     // the operator or the station wants it back
  kLinkLost,  // nobody was heard for a while
  kVision,    // lost, and did not come back
  kBattery,   // just enough left to get home
};

std::string_view to_string(HomeCause cause);

struct NavConfig {
  double height_m{1.0};              // above the floor
  double dock_height_m{0.0};         // the drone starts in the dock, this high above the floor. 0: it starts on the floor
  double guides_m{0.028};            // so high above its seat the drone is clear of the guides
  double first_step_m{0.10};         // then the setpoint jumps this far ahead at once, about as much as the drone lags
  double dock_lamp{0.3};             // brightest the lamp gets above the dock
  double dock_lamp_m{0.4};           // and so far out it may shine at full power again
  double leave_dock_m{0.8};          // from the dock it first flies this far straight ahead, away from the operator
  double rise_from_dock_m{0.08};
  double climb_speed{0.4};
  double cruise_speed{0.8};
  double shaky_speed{0.35};
  double settle_s{2.0};              // position must be trusted and stand still this long before takeoff
  double ground_wander_m{0.15};      // on the ground, moving more than this means the position is wrong
  double takeoff_wander_m{0.5};      // and during the climb, moving more than this to the side
  double arming_timeout_s{20.0};
  double climb_timeout_s{20.0};
  double landing_timeout_s{25.0};
  double arrive_m{0.15};
  double arrive_hold_s{0.5};
  double replan_s{2.0};              // look for a better path at least this often
  double unknown_cost{2.5};          // on the way to a goal, a metre of unseen space counts as this many
  double unknown_cost_home{10.0};    // and on the way home, where it should not explore, unless the way it came is blocked
  double worth_changing{0.8};        // a new path must cost less than this share of the old one, or the drone dithers
  int search_per_step{2000};         // cells the planner looks at per step, a few milliseconds of work
  double lost_hold_s{4.0};           // turn to where there is something to see and wait this long for lost vision to come back, then back out
  double recover_wait_s{4.0};        // after backing out, wait this long for vision, then go home without it
  double back_out_stuck_s{4.0};      // and so long without getting anywhere on the way back
  double flow_gap_s{0.5};            // the flow sensor often misses a moment. Only a longer gap counts as blind
  double blind_hold_s{1.0};          // if nothing measures movement any more, land after this long. The lamp may still help
  double found_again_s{1.0};         // landing blind, the drone carries on once movement has been measured again for so long
  double rescue_within_s{4.0};       // after a longer blind moment the position is too far off to go on with
  int max_rescues{3};                // but only this often, or it goes up and down in a stairwell for ever
  double back_out_margin_m{0.6};     // go this far back into the area where vision was good
  double give_up_s{6.0};             // no path to the goal for this long means unreachable
  double pane_radius_m{0.9};         // how far a recognised pane is assumed to reach, if no frame is seen before
  double no_progress_s{8.0};         // moving less than 0.3 m in this time means the plan does not work
  double dithering_s{25.0};          // and so does moving less than 1 m in this time
  double stuck_s{1.2};               // pushing without moving for this long means something invisible is in the way
  int max_dead_ends{2};              // this often it tries another way to a goal when it got nowhere on the one before
  int max_losses{3};                 // on one trip, or one climb, the drone carries on after this many short losses of vision
  int max_bumps{4};                  // this many invisible obstacles on one trip means unreachable
  double link_patience_s{8.0};       // after this long without a word from the station the drone comes home
  double facing_rad{0.15};           // a goal may ask for a heading. This close to it is enough
  int solid_voxels{12};              // this many occupied voxels right on the trail are no false echo: the way is blocked
  int mend_cells{4000};              // the planner may look at this many cells to get around something on the trail
  double mend_s{2.0};                // try that for so long, then take another way
  double follow_speed{1.3};          // near the operator, where the way is clear. People walk at up to about 1.3 m/s
  double give_way_acceleration{2.0};  // m/s^2, away from somebody who walks towards the drone. It has to lean by 12 degrees for that
  double meet_within_m{3.0};         // this near to the operator, and with the meeting point in sight, the drone stops retracing its way
  double home_moved_m{0.7};          // plan the way home anew if its end has moved this far
  double dock_leave_s{1.5};          // if the position is lost in front of the chest, it first moves away for so long, and only then stops and lands
  double wait_s{45.0};               // where the operator should be. Then the drone lands, because on the floor it lasts longer
  int max_dockings{2};               // each with a few tries of its own. Then it lands in front of the operator
  MeetingConfig meeting{};
  DockConfig docking{};
  EnergyConfig energy{};
  FollowConfig follow{};
};

struct NavCommand {
  NavPhase phase{NavPhase::kWaitEstimate};
  bool stream_setpoint{false};
  bool velocity_only{false};  // no position at all: ask only for zero speed
  Reference reference{};      // ENU
  bool request_offboard{false};
  bool request_arm{false};
  bool request_land{false};
  bool request_stop{false};   // it sits in the dock: motors off at once, without asking whether it has landed
  double lamp{0.0};           // 0 to 1
  std::string_view reason{};  // why the drone gave up on what it was asked to do
};

class Navigator {
 public:
  explicit Navigator(NavConfig config = {}, MapConfig map = {}, PlannerConfig planner = {});

  // Requests. Each returns false if the drone refuses.
  bool launch();
  bool go_to(const Vec3& goal);  // from the takeoff point: x along the nose at takeoff, y left, z up
  bool fly_to(const Vec3& place, std::optional<double> yaw = {});  // the same in the frame of the position estimate, and where to look then
  bool go_home();                // fly home and land
  bool resume();                 // cancel the way home, unless the drone has a reason of its own for it
  bool land();

  // New depth picture, already turned into rays in the same frame as the position. Also corrects the position by it.
  void see(const Vec3& origin, const std::vector<VoxelMap::Ray>& picture, bool dusty = false);
  void see_battery(double time_s, double power_w, double charge) { energy_.measure(time_s, power_w, charge); }
  // Call whenever anything arrives from the station. Once it has been heard, silence means the link is lost.
  void hear_station(double time_s) { heard_s_ = time_s; }
  // Average brightness of the camera picture, 0 to 255.
  void see_brightness(double brightness) { brightness_ = brightness; }
  // The position has slid away by about this much, and vision was cut off for that.
  void see_slide(double metres) { matcher_.slid(metres); }
  // Where the operator is now, from the station, in the frame of the position estimate. From the first time on, home is with them.
  void see_operator(const DockPlace& place);
  // Where they have walked, in the same frame, one place after the other from the start. Returns false for any other than next_step().
  bool see_step(std::uint32_t number, const Vec3& place);
  std::uint32_t next_step() const { return web_.next_step(); }
  // A marker of the dock. state is that of the moment of the picture, in the frame of the position estimate.
  void see_marker(const MarkerSeen& marker, const VehicleState& state) { docking_.see(marker, on_map(state)); }

  // Call at a steady rate. trust says how far the position can be believed.
  NavCommand update(const VehicleState& state, Trust trust);

  // Everything that goes in or out is in the frame of the position estimate, which drifts. Inside, the drone thinks in the
  // frame of its map, and this leads from one to the other.
  const FrameFix& fix() const { return matcher_.fix(); }

  NavPhase phase() const { return phase_; }
  GoalResult goal_result() const { return goal_result_; }
  const std::vector<Vec3>& path() const { return follower_.path(); }  // on the map
  int searches() const { return searches_; }  // for a path, finished so far
  PlanResult last_search() const { return last_search_; }
  int cells_searched() const { return planner_.cells_searched(); }
  int bumps() const { return all_bumps_; }  // invisible obstacles felt so far
  bool on_trail() const { return on_trail_; }
  int panes() const { return panes_; }  // glass surfaces found so far
  const VoxelMap& map() const { return map_; }
  const Trail& trail() const { return trail_; }
  Vec3 home() const { return home_; }
  bool meets_operator() const { return meeting_.known(); }
  DockPhase dock_phase() const { return docking_.phase(); }
  bool docked() const { return docked_; }
  const Docking& docking() const { return docking_; }
  HomeCause home_cause() const { return home_cause_; }
  double way_home_m() const;     // along the planned way or, if there is none yet, through places it has flown through
  double charge() const { return energy_.charge(now_); }
  double seconds_left() const { return energy_.seconds_left(now_, way_home_m()); }  // until the drone has to go home
  double planning_ms() const { return planning_ms_; }  // time the last step spent searching

 private:
  void enter(NavPhase phase);
  void land_because(std::string_view reason);
  double in_phase() const { return now_ - phase_start_; }
  bool in_flight() const;
  bool usable() const { return state_.estimate_valid && is_finite(state_.position); }
  bool measures_movement(Trust trust) const { return trust != Trust::kLost || state_.flow_works; }
  bool in_time_to_leave_dock() const { return phase_ == NavPhase::kDocking && now_ - blind_since_ <= config_.dock_leave_s; }
  void hold_here();
  double yaw_with_most_to_see() const;
  void back_out();
  void update_lamp(Trust trust);
  void react_to_trust(Trust trust);
  void watch_for_blindness(Trust trust);
  void step_ground(Trust trust);
  void step_climb(double dt);
  void step_travel(double dt, Trust trust);
  void step_hold(double dt, Trust trust);
  void step_back_out(double dt, Trust trust);
  void step_landing(Trust trust);
  void step_follow(double dt, Trust trust);
  void step_dock(Trust trust);
  void start_docking();
  void step_idle(double dt, Trust trust);
  bool steps_aside(double dt, Trust trust);
  bool keep_distance(const std::optional<Vec3>& point, double dt, Trust trust);
  void put_operator_on_map(bool drone_follows);
  std::vector<VoxelMap::Ray> without_operator(const Vec3& origin, const std::vector<VoxelMap::Ray>& rays) const;
  bool in_their_way() const;
  double leads_to_operator() const;
  bool gives_way() const;
  Vec3 bound_for() const;
  bool near_operator();
  void watch_operator();
  double hover_height() const { return config_.dock_height_m > 0.0 ? config_.dock_height_m + config_.rise_from_dock_m : config_.height_m; }
  bool found_again(Trust trust);
  bool room_below(double height_m) const;
  void resume_climb();
  void resume_goal();
  void go_home_now();
  void head_home(HomeCause cause, std::string_view why);
  void watch_battery();
  void watch_link();
  bool face_goal(double dt);
  bool turn_to(double wanted, double dt);  // on the spot. True once it is done
  bool trail_is_blocked() const;
  struct Anchor {
    Vec3 from{};
    double since{-1.0};
  };
  // Seconds since the drone last got this far away from the anchor, which then moves along.
  double stayed_near(Anchor& anchor, double distance_m);
  bool no_progress();
  void give_up_on_path();
  void plan_anew();
  void start_planning();
  void continue_planning();
  bool rather_keeps_old_path(const std::vector<Vec3>& path) const;
  bool noticed_invisible_obstacle();
  void block_ahead(const Vec3& way, double distance_m, double radius_m);
  bool try_another_way();
  void retrace();
  std::optional<Vec3> next_obstacle(double within_m) const;
  void keep_way_clear();
  bool mend_way();
  void leave_way(const Vec3& obstacle);
  NavCommand command() const;
  VehicleState on_map(const VehicleState& raw) const;
  bool set_goal(const Vec3& place, std::optional<double> yaw);

  NavConfig config_;
  VoxelMap map_;
  GlassFinder glass_;
  MapMatcher matcher_;
  Trust trust_{Trust::kLost};
  int panes_{0};
  Planner planner_;
  Trail trail_;
  FlownWeb web_;
  PathFollower follower_;
  VehicleState state_{};
  NavPhase phase_{NavPhase::kWaitEstimate};
  GoalResult goal_result_{GoalResult::kNone};
  Vec3 home_{};               // on the floor below the place of takeoff
  Vec3 takeoff_{};
  Meeting meeting_;
  Docking docking_;
  DockCommand dock_command_{};
  int dockings_{0};           // since the operator last walked
  bool lands_next_{false};    // it was asked to land while it docked
  bool docked_{false};
  Vec3 home_end_{};           // where the way home ended when it was planned
  Vec3 called_home_to_{};     // and where the operator was when the battery called the drone home
  double alone_since_{-1.0};  // at the meeting point, without news of the operator
  double home_yaw_{0.0};
  Vec3 goal_{};
  bool launch_requested_{false};
  std::optional<double> goal_yaw_{};
  bool homing_{false};        // whatever happens in between, the drone is on its way home
  HomeCause home_cause_{HomeCause::kNone};
  EnergyModel energy_;
  double heard_s_{-1.0};      // when the station was last heard, negative if never
  int blocked_ways_{0};       // times the way it came turned out to be blocked
  bool on_trail_{false};      // following places it has flown through, instead of a planned path
  double way_blocked_since_{-1.0};
  double last_mend_{-1e9};
  bool aborted_{false};
  std::string_view reason_{};
  double now_{0.0};
  double phase_start_{0.0};
  double guessing_since_{-1.0};
  bool backed_out_{false};  // since vision was lost
  Vec3 resting_at_{};
  double resting_yaw_{0.0};
  std::optional<double> look_to_{};  // where to turn while it waits for vision
  double trusted_since_{-1.0};
  double blind_since_{-1.0};
  bool landing_blind_{false};  // because it did not know where it was
  double found_since_{-1.0};
  double lost_at_{0.0};        // when it stopped knowing where it was
  int rescues_{0};
  double waiting_since_{-1.0};
  double last_plan_{-1e9};    // when the last search began
  bool planning_{false};      // a search is under way
  bool way_found_{false};     // by the last finished search
  double last_way_{0.0};      // when there last was a path to the goal
  double arrived_since_{-1.0};
  double stuck_since_{-1.0};
  Anchor near_{}, around_{};
  bool ignore_map_{false};
  int bumps_{0};
  int dead_ends_{0};          // on the way to this goal
  int all_bumps_{0};
  int searches_{0};
  PlanResult last_search_{PlanResult::kFound};
  int losses_{0};
  double climb_height_{0.0};
  double left_dock_m_{0.0};
  bool climbed_{false};       // reached its flying height once
  double brightness_{128.0};
  double lamp_{0.0};
  double planning_ms_{0.0};
};

}  // namespace buzz
