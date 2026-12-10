#ifndef GOAL_COMMITMENT_HPP_
#define GOAL_COMMITMENT_HPP_

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/point.hpp>

#include "roadmap_explorer/Frontier.hpp"

namespace roadmap_explorer
{

// Keeps one exploration goal across frontier searches. Each search re-detects
// the frontiers, and a frontier's goal point moves as the map grows, so the
// goal is identified by its position: the achievable frontier nearest the
// point first committed to, within match_radius of it.
//
// The goal is kept until no such frontier has been left for lost_grace
// seconds (it was explored or became unreachable), the robot reaches it, or
// the robot has not got min_progress closer to it for stuck_timeout seconds.
// Until lost_grace ends the last frontier seen there stays the goal, so a
// frontier dropped by a single search does not change it.
//
// The goal counts as reached when the planner rejects a frontier at it as
// within reach of the robot, or when it stays lost for lost_grace with the
// robot within reached_radius of where it was last seen. A frontier still
// there after that is one the sensors cannot clear, so frontiers within
// match_radius of a reached goal are neither chosen nor matched again in the
// session.
//
// The goal ends at once, without grace, when a frontier at it is blacklisted
// or the caller's excluded() rejects its point: Nav2 failed there, or it is
// outside the exploration boundary.
//
// A goal given up for lack of progress is set aside for retry_cooldown
// seconds, or until no other frontier is left, and is given up for good on
// its max_attempts-th time.
class GoalCommitment
{
public:
  struct Settings
  {
    double match_radius;    // m
    double stuck_timeout;   // s
    double min_progress;    // m
    double retry_cooldown;  // s
    int64_t max_attempts;
    double lost_grace;      // s
    double reached_radius;  // m
  };

  enum class Outcome
  {
    None,       // nothing committed
    Kept,       // frontier continues the committed goal, or is the last one
                // seen there while lost_grace lasts
    Lost,       // no achievable frontier has been left at the committed goal
                // for lost_grace seconds
    Reached,    // the robot arrived at the goal; frontiers near it are
                // held back from now on
    Excluded,   // a frontier at the goal is blacklisted, or excluded()
                // rejects its point
    SetAside,   // frontier is the committed goal, which made no progress in time
    GivenUp,    // as SetAside, on the last allowed attempt; frontiers within
                // match_radius of it or of the committed point are marked
                // blacklisted
  };

  struct Decision
  {
    Outcome outcome;
    FrontierPtr frontier;
  };

  using Remaining = std::function<double(const FrontierPtr &)>;
  // Whether a point may no longer be a goal: blacklisted, or outside the
  // exploration boundary.
  using Excluded = std::function<bool(const geometry_msgs::msg::Point &)>;

  // Throws RoadmapExplorerException naming the first invalid setting.
  static void validate(const Settings & settings);

  // Marks the frontiers at reached goals as blacklisted for this search, and
  // those at goals set aside and still cooling down unless that would leave
  // none. Call it only when choosing a new goal, after keep.
  void holdBack(const std::vector<FrontierPtr> & frontiers, double now, const Settings & settings);

  // remaining gives the travel distance from the robot to a frontier, robot
  // is the robot's position, and now is a time in seconds. Any outcome but
  // Kept ends the commitment. Call it on every search, also one that found
  // no achievable frontier, so an arrival or a loss is seen when it happens.
  Decision keep(
    const std::vector<FrontierPtr> & frontiers, const Remaining & remaining,
    const geometry_msgs::msg::Point & robot, double now, const Settings & settings,
    const Excluded & excluded = {});

  void commit(const FrontierPtr & frontier, double remaining, double now);

  // The point the goal was committed to, while there is a goal.
  const std::optional<geometry_msgs::msg::Point> & committedPoint() const {return anchor_;}

  void clear();

  // Whether the last keep held the goal through grace with no frontier at it.
  bool missing() const {return lost_at_.has_value();}

private:
  struct SetAsideGoal
  {
    geometry_msgs::msg::Point point;
    int64_t attempts;
    double until;
  };

  bool nearReached(const geometry_msgs::msg::Point & point, const Settings & settings) const;

  std::optional<geometry_msgs::msg::Point> anchor_;
  FrontierPtr last_;
  double reference_ = 0.0;
  double progress_at_ = 0.0;
  std::optional<double> lost_at_;
  std::vector<SetAsideGoal> set_aside_;
  std::vector<geometry_msgs::msg::Point> reached_;
};

}  // namespace roadmap_explorer

#endif  // GOAL_COMMITMENT_HPP_
