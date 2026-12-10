#include <gtest/gtest.h>

#include <limits>
#include <map>
#include <memory>
#include <vector>

#include "roadmap_explorer/GoalCommitment.hpp"
#include "roadmap_explorer/util/Logger.hpp"

namespace roadmap_explorer
{
namespace
{
using Outcome = GoalCommitment::Outcome;

// No grace, so a goal missing from one search is lost at once.
constexpr GoalCommitment::Settings kSettings{1.0, 30.0, 0.25, 300.0, 3, 0.0, 1.5};
constexpr GoalCommitment::Settings kGrace{1.0, 30.0, 0.25, 300.0, 3, 3.0, 1.5};

geometry_msgs::msg::Point at(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

FrontierPtr frontier(double x, double y)
{
  auto f = std::make_shared<Frontier>();
  f->setGoalPoint(x, y);
  f->setUID(generateUID(f));
  f->setAchievability(true);
  return f;
}

class GoalCommitmentTest : public ::testing::Test
{
protected:
  GoalCommitment::Decision keep(
    const std::vector<FrontierPtr> & frontiers, double now,
    const GoalCommitment::Settings & settings = kSettings, geometry_msgs::msg::Point robot = at(0, 0),
    const GoalCommitment::Excluded & excluded = {})
  {
    return commitment_.keep(
      frontiers, [this](const FrontierPtr & f) {return remaining_.at(f);}, robot, now, settings,
      excluded);
  }

  GoalCommitment commitment_;
  std::map<FrontierPtr, double> remaining_;
};

TEST_F(GoalCommitmentTest, NothingIsKeptBeforeACommitment)
{
  EXPECT_EQ(keep({frontier(1.0, 0.0)}, 0.0).outcome, Outcome::None);
}

TEST_F(GoalCommitmentTest, FollowsTheCommittedFrontierAsItsPointMoves)
{
  auto first = frontier(3.0, 0.0);
  commitment_.commit(first, 3.0, 0.0);

  auto moved = frontier(3.4, 0.3);
  auto other = frontier(-3.0, 0.0);
  remaining_ = {{moved, 3.4}, {other, 2.0}};
  const auto decision = keep({other, moved}, 1.0);
  EXPECT_EQ(decision.outcome, Outcome::Kept);
  EXPECT_EQ(decision.frontier, moved);
}

TEST_F(GoalCommitmentTest, KeepsTheNearestMatchToTheFirstCommittedPoint)
{
  commitment_.commit(frontier(3.0, 0.0), 3.0, 0.0);
  auto near = frontier(3.2, 0.0);
  auto edge = frontier(3.0, 0.9);
  remaining_ = {{near, 3.2}, {edge, 3.1}};
  EXPECT_EQ(keep({edge, near}, 1.0).frontier, near);

  // A later drift of the match does not move the committed point.
  auto drifted = frontier(3.9, 0.0);
  auto beyond = frontier(4.1, 0.0);
  remaining_ = {{drifted, 3.9}, {beyond, 4.1}};
  EXPECT_EQ(keep({drifted}, 2.0).frontier, drifted);
  EXPECT_EQ(keep({beyond}, 3.0).outcome, Outcome::Lost);
}

TEST_F(GoalCommitmentTest, LosesTheGoalWhenNoAchievableFrontierIsLeftAtIt)
{
  auto goal = frontier(3.0, 0.0);
  commitment_.commit(goal, 3.0, 0.0);
  auto unreachable = frontier(3.1, 0.0);
  unreachable->setAchievability(false);

  const auto decision = keep({unreachable, frontier(-3.0, 0.0)}, 1.0);
  EXPECT_EQ(decision.outcome, Outcome::Lost);
  EXPECT_EQ(decision.frontier, goal);
  EXPECT_EQ(keep({frontier(3.0, 0.0)}, 2.0).outcome, Outcome::None);
}

TEST_F(GoalCommitmentTest, SlowProgressKeepsTheGoal)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  // 0.25 m every 29 s is slow, but it is progress.
  for (int step = 1; step <= 6; ++step) {
    remaining_[goal] = 5.0 - 0.25 * step;
    EXPECT_EQ(keep({goal}, 29.0 * step).outcome, Outcome::Kept) << step;
  }
}

TEST_F(GoalCommitmentTest, GivesUpAfterTheStuckTimeoutWithoutProgress)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  // Moving about without getting 0.25 m closer is not progress.
  remaining_[goal] = 4.8;
  EXPECT_EQ(keep({goal}, 10.0).outcome, Outcome::Kept);
  remaining_[goal] = 5.6;
  EXPECT_EQ(keep({goal}, 20.0).outcome, Outcome::Kept);
  remaining_[goal] = 4.9;
  EXPECT_EQ(keep({goal}, 29.9).outcome, Outcome::Kept);

  const auto decision = keep({goal}, 30.0);
  EXPECT_EQ(decision.outcome, Outcome::SetAside);
  EXPECT_EQ(decision.frontier, goal);
  EXPECT_EQ(keep({goal}, 31.0).outcome, Outcome::None);
}

TEST_F(GoalCommitmentTest, ProgressRestartsTheStuckTimer)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  remaining_[goal] = 4.7;
  EXPECT_EQ(keep({goal}, 25.0).outcome, Outcome::Kept);
  EXPECT_EQ(keep({goal}, 54.9).outcome, Outcome::Kept);
  EXPECT_EQ(keep({goal}, 55.0).outcome, Outcome::SetAside);
}

TEST_F(GoalCommitmentTest, RefusesSettingsThatAreNotPositive)
{
  const auto remaining = [](const FrontierPtr &) {return 1.0;};
  for (const auto settings : {GoalCommitment::Settings{0.0, 30.0, 0.25, 300.0, 3, 3.0, 1.5},
      GoalCommitment::Settings{1.0, -1.0, 0.25, 300.0, 3, 3.0, 1.5},
      GoalCommitment::Settings{1.0, 30.0, std::numeric_limits<double>::quiet_NaN(), 300.0, 3, 3.0,
        1.5},
      GoalCommitment::Settings{1.0, 30.0, 0.25, 0.0, 3, 3.0, 1.5},
      GoalCommitment::Settings{1.0, 30.0, 0.25, 300.0, 0, 3.0, 1.5},
      GoalCommitment::Settings{1.0, 30.0, 0.25, 300.0, 3, -1.0, 1.5},
      GoalCommitment::Settings{1.0, 30.0, 0.25, 300.0, 3, 3.0, 0.0}})
  {
    EXPECT_THROW(GoalCommitment::validate(settings), RoadmapExplorerException);
    EXPECT_THROW(commitment_.keep({}, remaining, at(0, 0), 0.0, settings), RoadmapExplorerException);
    EXPECT_THROW(commitment_.holdBack({}, 0.0, settings), RoadmapExplorerException);
  }
}
TEST_F(GoalCommitmentTest, HoldsBackASetAsideGoalUntilItsCooldownEnds)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  remaining_[goal] = 5.0;
  ASSERT_EQ(keep({goal}, 30.0).outcome, Outcome::SetAside);

  auto again = frontier(5.2, 0.1);
  auto other = frontier(-3.0, 0.0);
  commitment_.holdBack({again, other}, 31.0, kSettings);
  EXPECT_TRUE(again->isBlacklisted());
  EXPECT_FALSE(other->isBlacklisted());

  auto later = frontier(5.2, 0.1);
  commitment_.holdBack({later, frontier(-3.0, 0.0)}, 330.0, kSettings);
  EXPECT_FALSE(later->isBlacklisted());
}

TEST_F(GoalCommitmentTest, RetriesASetAsideGoalEarlyWhenNoOtherFrontierIsLeft)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  remaining_[goal] = 5.0;
  ASSERT_EQ(keep({goal}, 30.0).outcome, Outcome::SetAside);

  auto again = frontier(5.2, 0.1);
  auto unreachable = frontier(-3.0, 0.0);
  unreachable->setAchievability(false);
  commitment_.holdBack({again, unreachable}, 31.0, kSettings);
  EXPECT_FALSE(again->isBlacklisted());
}

TEST_F(GoalCommitmentTest, GivesUpForGoodOnTheLastAttempt)
{
  const Outcome expected[] = {Outcome::SetAside, Outcome::SetAside, Outcome::GivenUp};
  for (int attempt = 0; attempt < 3; ++attempt) {
    const double start = 1000.0 * attempt;
    auto goal = frontier(5.0 + 0.1 * attempt, 0.0);
    commitment_.commit(goal, 5.0, start);
    remaining_[goal] = 5.0;
    const auto decision = keep({goal}, start + 30.0);
    EXPECT_EQ(decision.outcome, expected[attempt]) << attempt;
    EXPECT_EQ(decision.frontier, goal);
  }
  // Giving up for good leaves the blacklist to exclude it.
  auto again = frontier(5.0, 0.0);
  commitment_.holdBack({again, frontier(-3.0, 0.0)}, 2031.0, kSettings);
  EXPECT_FALSE(again->isBlacklisted());
}
TEST_F(GoalCommitmentTest, CountsAttemptsAtTheCommittedPointDespiteDrift)
{
  // Set aside at 3.0, retried at 3.8, and tracked to 4.2 before timing out:
  // 4.2 is beyond match_radius of the first record but it is the same goal.
  auto first = frontier(3.0, 0.0);
  commitment_.commit(first, 3.0, 0.0);
  remaining_[first] = 3.0;
  ASSERT_EQ(keep({first}, 30.0).outcome, Outcome::SetAside);

  auto retry = frontier(3.8, 0.0);
  commitment_.commit(retry, 3.0, 1000.0);
  auto tracked = frontier(4.2, 0.0);
  remaining_[tracked] = 3.0;
  ASSERT_EQ(keep({tracked}, 1030.0).outcome, Outcome::SetAside);
  // The renewed cooldown covers where the frontier timed out.
  auto there = frontier(4.2, 0.0);
  commitment_.holdBack({there, frontier(-3.0, 0.0)}, 1031.0, kSettings);
  EXPECT_TRUE(there->isBlacklisted());

  auto third = frontier(3.4, 0.0);
  commitment_.commit(third, 3.0, 2000.0);
  remaining_[third] = 3.0;
  EXPECT_EQ(keep({third}, 2030.0).outcome, Outcome::GivenUp);
}

TEST_F(GoalCommitmentTest, GivingUpMarksEveryFrontierAtTheGoal)
{
  constexpr GoalCommitment::Settings once{1.0, 30.0, 0.25, 300.0, 1, 0.0, 1.5};
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  auto neighbour = frontier(5.6, 0.3);
  auto other = frontier(-3.0, 0.0);
  const auto decision = commitment_.keep(
    {goal, neighbour, other}, [](const FrontierPtr &) {return 5.0;}, at(0, 0), 30.0, once);
  ASSERT_EQ(decision.outcome, Outcome::GivenUp);
  EXPECT_TRUE(goal->isBlacklisted());
  EXPECT_TRUE(neighbour->isBlacklisted());
  EXPECT_FALSE(other->isBlacklisted());
}

TEST_F(GoalCommitmentTest, KeepsTheGoalWhileItIsMissingForLessThanTheGrace)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  auto other = frontier(-3.0, 0.0);
  remaining_ = {{other, 3.0}};
  // Dropped by two searches, then found again: the goal never changes.
  for (double now : {1.0, 2.0}) {
    const auto decision = keep({other}, now, kGrace);
    EXPECT_EQ(decision.outcome, Outcome::Kept) << now;
    EXPECT_EQ(decision.frontier, goal) << now;
  }
  auto back = frontier(5.1, 0.0);
  remaining_[back] = 4.0;
  EXPECT_EQ(keep({other, back}, 3.0, kGrace).frontier, back);

  // The grace starts again with each loss.
  EXPECT_EQ(keep({other}, 5.0, kGrace).outcome, Outcome::Kept);
  EXPECT_EQ(keep({other}, 7.9, kGrace).outcome, Outcome::Kept);
  const auto decision = keep({other}, 8.0, kGrace);
  EXPECT_EQ(decision.outcome, Outcome::Lost);
  EXPECT_EQ(decision.frontier, back);
}

TEST_F(GoalCommitmentTest, LosesTheGoalAtOnceWhenItIsBlacklisted)
{
  commitment_.commit(frontier(5.0, 0.0), 5.0, 0.0);
  auto failed = frontier(5.1, 0.0);
  failed->setBlacklisted(true);
  EXPECT_EQ(keep({failed}, 1.0, kGrace).outcome, Outcome::Excluded);
}

TEST_F(GoalCommitmentTest, EndsAtOnceWhenItsPointIsExcluded)
{
  commitment_.commit(frontier(5.0, 0.0), 5.0, 0.0);
  auto other = frontier(-3.0, 0.0);
  remaining_ = {{other, 3.0}};
  // Blacklisted by an earlier Nav2 failure, or outside a new boundary, with
  // no frontier found there on this search.
  const auto outside = [](const geometry_msgs::msg::Point & p) {return p.x > 4.0;};
  EXPECT_EQ(keep({other}, 1.0, kGrace, at(0, 0), outside).outcome, Outcome::Excluded);
  EXPECT_EQ(keep({other}, 2.0, kGrace).outcome, Outcome::None);
}

TEST_F(GoalCommitmentTest, ANearbyMissIsNotAnArrival)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  auto other = frontier(-3.0, 0.0);
  remaining_ = {{other, 6.0}};
  // 1.4 m short, beyond the planner's closeness rejection, one search misses it.
  const auto near = at(3.6, 0.0);
  EXPECT_EQ(keep({other}, 1.0, kGrace, near).outcome, Outcome::Kept);
  auto back = frontier(5.0, 0.1);
  remaining_[back] = 1.4;
  const auto decision = keep({other, back}, 2.0, kGrace, near);
  EXPECT_EQ(decision.outcome, Outcome::Kept);
  EXPECT_EQ(decision.frontier, back);

  // Gone for the whole grace with the robot there: reached.
  EXPECT_EQ(keep({other}, 3.0, kGrace, near).outcome, Outcome::Kept);
  EXPECT_EQ(keep({other}, 6.0, kGrace, near).outcome, Outcome::Reached);
  auto again = frontier(5.0, 0.0);
  commitment_.holdBack({again, other}, 7.0, kGrace);
  EXPECT_TRUE(again->isBlacklisted());
}

TEST_F(GoalCommitmentTest, DoesNotFollowItsFrontierIntoAReachedRegion)
{
  commitment_.commit(frontier(5.0, 0.0), 5.0, 0.0);
  auto close = frontier(5.0, 0.1);
  close->setAchievability(false);
  close->setWithinReach(true);
  ASSERT_EQ(keep({close}, 1.0, kGrace, at(4.5, 0.0)).outcome, Outcome::Reached);

  // The next goal starts just outside the reached region and its frontier
  // drifts into it.
  commitment_.commit(frontier(6.2, 0.0), 1.7, 2.0);
  auto drifted = frontier(5.9, 0.0);
  remaining_ = {{drifted, 1.4}};
  const auto decision = keep({drifted}, 3.0, kGrace, at(4.5, 0.0));
  EXPECT_EQ(decision.outcome, Outcome::Kept);
  EXPECT_NE(decision.frontier, drifted);
  EXPECT_TRUE(commitment_.missing());
}

TEST_F(GoalCommitmentTest, DoesNotReturnToAReachedGoal)
{
  auto goal = frontier(5.0, 0.0);
  commitment_.commit(goal, 5.0, 0.0);
  // Within 1 m the explorer no longer finds the frontier achievable.
  auto close = frontier(5.0, 0.1);
  close->setAchievability(false);
  close->setWithinReach(true);
  const auto decision = keep({close}, 10.0, kGrace, at(4.1, 0.0));
  EXPECT_EQ(decision.outcome, Outcome::Reached);
  EXPECT_EQ(decision.frontier, goal);

  // Driving away makes it achievable again, but it is held back for good.
  auto again = frontier(5.3, 0.2);
  auto other = frontier(-3.0, 0.0);
  commitment_.holdBack({again, other}, 2000.0, kGrace);
  EXPECT_TRUE(again->isBlacklisted());
  EXPECT_FALSE(other->isBlacklisted());

  // Even when it is the only frontier left.
  auto only = frontier(5.3, 0.2);
  commitment_.holdBack({only}, 2001.0, kGrace);
  EXPECT_TRUE(only->isBlacklisted());
}
}  // namespace
}  // namespace roadmap_explorer
