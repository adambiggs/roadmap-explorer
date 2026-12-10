#include "roadmap_explorer/GoalCommitment.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <string>

#include "roadmap_explorer/util/Logger.hpp"

namespace roadmap_explorer
{
namespace
{
void requirePositive(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw RoadmapExplorerException(std::string("fullPathOptimizer.") + name +
            " must be finite and positive");
  }
}

double offset(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool available(const FrontierPtr & frontier)
{
  return frontier->isAchievable() && !frontier->isBlacklisted();
}
}  // namespace

void GoalCommitment::validate(const Settings & settings)
{
  requirePositive(settings.match_radius, "goal_match_radius");
  requirePositive(settings.stuck_timeout, "goal_stuck_timeout");
  requirePositive(settings.min_progress, "goal_min_progress");
  requirePositive(settings.retry_cooldown, "goal_retry_cooldown");
  requirePositive(settings.reached_radius, "goal_reached_radius");
  if (!std::isfinite(settings.lost_grace) || settings.lost_grace < 0.0) {
    throw RoadmapExplorerException(
            "fullPathOptimizer.goal_lost_grace must be finite and not negative");
  }
  if (settings.max_attempts < 1) {
    throw RoadmapExplorerException("fullPathOptimizer.goal_max_attempts must be at least 1");
  }
}

void GoalCommitment::holdBack(
  const std::vector<FrontierPtr> & frontiers, double now, const Settings & settings)
{
  validate(settings);
  std::vector<FrontierPtr> held;
  bool other_left = false;
  for (const auto & frontier : frontiers) {
    if (!available(frontier)) {
      continue;
    }
    if (nearReached(frontier->getGoalPoint(), settings)) {
      frontier->setBlacklisted(true);
      continue;
    }
    const auto cooling = std::any_of(
      set_aside_.begin(), set_aside_.end(), [&](const SetAsideGoal & goal) {
        return now < goal.until &&
               offset(frontier->getGoalPoint(), goal.point) <= settings.match_radius;
      });
    if (cooling) {
      held.push_back(frontier);
    } else {
      other_left = true;
    }
  }
  // With nothing else left to explore, retry a goal set aside early rather
  // than finish exploration without it.
  if (other_left) {
    for (auto & frontier : held) {
      frontier->setBlacklisted(true);
    }
  }
}

GoalCommitment::Decision GoalCommitment::keep(
  const std::vector<FrontierPtr> & frontiers, const Remaining & remaining,
  const geometry_msgs::msg::Point & robot, double now, const Settings & settings,
  const Excluded & excluded)
{
  validate(settings);
  if (!anchor_) {
    return {Outcome::None, nullptr};
  }

  const auto at_goal = [&](const FrontierPtr & frontier) {
      return offset(frontier->getGoalPoint(), *anchor_) <= settings.match_radius;
    };
  FrontierPtr match;
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto & frontier : frontiers) {
    // A frontier that drifted into a reached region does not continue the goal.
    if (!available(frontier) || nearReached(frontier->getGoalPoint(), settings)) {
      continue;
    }
    const double d = offset(frontier->getGoalPoint(), *anchor_);
    if (d <= settings.match_radius && d < nearest) {
      nearest = d;
      match = frontier;
    }
  }
  if (!match) {
    auto lost = last_;
    // Nav2 failed there, or the boundary now leaves it out: end it at once.
    const auto blacklisted = std::any_of(
      frontiers.begin(), frontiers.end(), [&](const FrontierPtr & frontier) {
        return frontier->isBlacklisted() && at_goal(frontier);
      });
    if (blacklisted ||
      (excluded && (excluded(*anchor_) || excluded(lost->getGoalPoint()))))
    {
      clear();
      return {Outcome::Excluded, lost};
    }
    // The planner drops a frontier the robot is about to reach.
    const auto within_reach = std::any_of(
      frontiers.begin(), frontiers.end(), [&](const FrontierPtr & frontier) {
        return frontier->isWithinReach() && at_goal(frontier);
      });
    if (within_reach) {
      reached_.push_back(lost->getGoalPoint());
      clear();
      return {Outcome::Reached, lost};
    }
    if (!lost_at_) {
      lost_at_ = now;
    }
    if (now - *lost_at_ < settings.lost_grace) {
      return {Outcome::Kept, lost};
    }
    // Missing for the whole grace near the robot: explored on arrival.
    const bool reached = offset(robot, lost->getGoalPoint()) <= settings.reached_radius;
    if (reached) {
      reached_.push_back(lost->getGoalPoint());
    }
    clear();
    return {reached ? Outcome::Reached : Outcome::Lost, lost};
  }

  lost_at_.reset();
  last_ = match;
  const double distance = remaining(match);
  if (distance <= reference_ - settings.min_progress) {
    reference_ = distance;
    progress_at_ = now;
    return {Outcome::Kept, match};
  }
  if (now - progress_at_ < settings.stuck_timeout) {
    return {Outcome::Kept, match};
  }

  // Count attempts by the point each one was committed to as well as where
  // it timed out, so drift of the frontier does not start a new count.
  const auto committed = *anchor_;
  clear();
  const auto & reached = match->getGoalPoint();
  auto earlier = std::find_if(
    set_aside_.begin(), set_aside_.end(), [&](const SetAsideGoal & goal) {
      return offset(committed, goal.point) <= settings.match_radius ||
             offset(reached, goal.point) <= settings.match_radius;
    });
  if (earlier == set_aside_.end()) {
    set_aside_.push_back({reached, 0, 0.0});
    earlier = std::prev(set_aside_.end());
  }
  // Hold back where the frontier now is.
  earlier->point = reached;
  earlier->attempts += 1;
  earlier->until = now + settings.retry_cooldown;
  if (earlier->attempts >= settings.max_attempts) {
    set_aside_.erase(earlier);
    for (const auto & frontier : frontiers) {
      const auto & point = frontier->getGoalPoint();
      if (offset(point, reached) <= settings.match_radius ||
        offset(point, committed) <= settings.match_radius)
      {
        frontier->setBlacklisted(true);
      }
    }
    return {Outcome::GivenUp, match};
  }
  return {Outcome::SetAside, match};
}

bool GoalCommitment::nearReached(
  const geometry_msgs::msg::Point & point, const Settings & settings) const
{
  return std::any_of(
    reached_.begin(), reached_.end(), [&](const geometry_msgs::msg::Point & reached) {
      return offset(point, reached) <= settings.match_radius;
    });
}

void GoalCommitment::commit(const FrontierPtr & frontier, double remaining, double now)
{
  anchor_ = frontier->getGoalPoint();
  last_ = frontier;
  reference_ = remaining;
  progress_at_ = now;
  lost_at_.reset();
}

void GoalCommitment::clear()
{
  anchor_.reset();
  last_.reset();
  lost_at_.reset();
}

}  // namespace roadmap_explorer
