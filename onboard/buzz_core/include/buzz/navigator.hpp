// The drone's own pilot. It takes off, flies to goals around obstacles, and gets itself home or down
// when something goes wrong. It needs no radio link and has the final say over every request.
// Pure logic: time, state and depth pictures go in, commands come out.
#pragma once

#include <string_view>
#include <vector>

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
  kHolding,       // vision lost: stop, lamp on, wait a moment for it to come back
  kBackingOut,    // slowly back along the trail to where vision was good
  kLanding,
  kDone,
  kAborted,
};

std::string_view to_string(NavPhase phase);

enum class GoalResult { kNone, kActive, kReached, kUnreachable, kInterrupted };

std::string_view to_string(GoalResult result);

struct NavConfig {
  double height_m{1.0};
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
  double unknown_cost_home{10.0};    // and on the way home, where the drone should not explore
  double worth_changing{0.8};        // a new path must cost less than this share of the old one, or the drone dithers
  int search_per_step{2000};         // cells the planner looks at per step, a few milliseconds of work
  double lost_hold_s{4.0};           // turn to where there is something to see and wait this long for lost vision to come back, then back out
  double recover_wait_s{4.0};        // after backing out, wait this long for vision, then go home without it
  double back_out_stuck_s{4.0};      // and so long without getting anywhere on the way back
  double flow_gap_s{0.5};            // the flow sensor often misses a moment. Only a longer gap counts as blind
  double blind_hold_s{1.0};          // if nothing measures movement any more, land after this long. The lamp may still help
  double back_out_margin_m{0.6};     // go this far back into the area where vision was good
  double give_up_s{6.0};             // no path to the goal for this long means unreachable
  double pane_radius_m{0.9};         // how far a recognised pane is assumed to reach, if no frame is seen before
  double no_progress_s{8.0};         // moving less than 0.3 m in this time means the plan does not work
  double dithering_s{25.0};          // and so does moving less than 1 m in this time
  double stuck_s{1.2};               // pushing without moving for this long means something invisible is in the way
  int max_losses{3};                 // on one trip, or one climb, the drone carries on after this many short losses of vision
  int max_bumps{4};                  // this many invisible obstacles on one trip means unreachable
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
  double lamp{0.0};           // 0 to 1
  std::string_view reason{};  // why the drone gave up on what it was asked to do
};

class Navigator {
 public:
  explicit Navigator(NavConfig config = {}, MapConfig map = {}, PlannerConfig planner = {});

  // Requests. Each returns false if the drone refuses.
  bool launch();
  bool go_to(const Vec3& goal);  // from the takeoff point: x along the nose at takeoff, y left, z up
  bool go_home();                // fly home and land
  bool land();

  // New depth picture, already turned into rays in the same frame as the position.
  void see(const Vec3& origin, const std::vector<VoxelMap::Ray>& rays, bool dusty = false);
  // Average brightness of the camera picture, 0 to 255.
  void see_brightness(double brightness) { brightness_ = brightness; }

  // Call at a steady rate. trust says how far the position can be believed.
  NavCommand update(const VehicleState& state, Trust trust);

  NavPhase phase() const { return phase_; }
  GoalResult goal_result() const { return goal_result_; }
  const std::vector<Vec3>& path() const { return follower_.path(); }
  int searches() const { return searches_; }  // for a path, finished so far
  PlanResult last_search() const { return last_search_; }
  int cells_searched() const { return planner_.cells_searched(); }
  int bumps() const { return all_bumps_; }  // invisible obstacles felt so far
  bool on_trail() const { return on_trail_; }
  int panes() const { return panes_; }  // glass surfaces found so far
  const VoxelMap& map() const { return map_; }
  const Trail& trail() const { return trail_; }
  Vec3 home() const { return home_; }
  double planning_ms() const { return planning_ms_; }  // time the last step spent searching

 private:
  void enter(NavPhase phase);
  void land_because(std::string_view reason);
  double in_phase() const { return now_ - phase_start_; }
  bool in_flight() const;
  bool usable() const { return state_.estimate_valid && is_finite(state_.position); }
  void hold_here();
  double yaw_with_most_to_see() const;
  void back_out();
  void update_lamp(Trust trust);
  void react_to_trust(Trust trust);
  void watch_for_blindness(Trust trust);
  void step_ground(Trust trust);
  void step_climb(double dt);
  void step_travel(double dt, Trust trust);
  void step_hold(Trust trust);
  void step_back_out(double dt, Trust trust);
  void resume_climb();
  void resume_goal();
  void go_home_now();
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
  void use_trail_home();
  NavCommand command() const;

  NavConfig config_;
  VoxelMap map_;
  GlassFinder glass_;
  int panes_{0};
  Planner planner_;
  Trail trail_;
  PathFollower follower_;
  VehicleState state_{};
  NavPhase phase_{NavPhase::kWaitEstimate};
  GoalResult goal_result_{GoalResult::kNone};
  Vec3 home_{};
  double home_yaw_{0.0};
  Vec3 goal_{};
  bool launch_requested_{false};
  bool homing_{false};        // whatever happens in between, the drone is on its way home
  bool on_trail_{false};      // following breadcrumbs instead of a planned path
  bool aborted_{false};
  std::string_view reason_{};
  double now_{0.0};
  double phase_start_{0.0};
  double guessing_since_{-1.0};
  bool backed_out_{false};  // since vision was lost
  Vec3 resting_at_{};
  double resting_yaw_{0.0};
  double trusted_since_{-1.0};
  double blind_since_{-1.0};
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
  int all_bumps_{0};
  int searches_{0};
  PlanResult last_search_{PlanResult::kFound};
  int losses_{0};
  double climb_height_{0.0};
  bool climbed_{false};       // reached its flying height once
  double brightness_{128.0};
  double lamp_{0.0};
  double planning_ms_{0.0};
};

}  // namespace buzz
