// Writes which settings each planner of OMPL has, one `PLANNER SETTING` a line. Built by moveit_parameters.py.

#include <iostream>
#include <memory>
#include <string>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/goals/GoalState.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/planners/AnytimePathShortening.h>
#include <ompl/geometric/planners/est/BiEST.h>
#include <ompl/geometric/planners/est/EST.h>
#include <ompl/geometric/planners/est/ProjEST.h>
#include <ompl/geometric/planners/fmt/BFMT.h>
#include <ompl/geometric/planners/fmt/FMT.h>
#include <ompl/geometric/planners/kpiece/BKPIECE1.h>
#include <ompl/geometric/planners/kpiece/KPIECE1.h>
#include <ompl/geometric/planners/kpiece/LBKPIECE1.h>
#include <ompl/geometric/planners/pdst/PDST.h>
#include <ompl/geometric/planners/prm/LazyPRM.h>
#include <ompl/geometric/planners/prm/LazyPRMstar.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/geometric/planners/prm/SPARS.h>
#include <ompl/geometric/planners/prm/SPARStwo.h>
#include <ompl/geometric/planners/rrt/BiTRRT.h>
#include <ompl/geometric/planners/rrt/LBTRRT.h>
#include <ompl/geometric/planners/rrt/LazyRRT.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/planners/rrt/TRRT.h>
#include <ompl/geometric/planners/sbl/SBL.h>
#include <ompl/geometric/planners/stride/STRIDE.h>

namespace og = ompl::geometric;

int main() {
  auto space = std::make_shared<ompl::base::RealVectorStateSpace>(2);
  space->setBounds(0.0, 1.0);
  auto si = std::make_shared<ompl::base::SpaceInformation>(space);
  si->setStateValidityChecker([](const ompl::base::State*) { return true; });
  si->setup();
  ompl::msg::noOutputHandler();
  // The names that MoveIt gives them.
#define PLANNER(NAME, KIND)                                                           \
  {                                                                                   \
    og::KIND planner(si);                                                             \
    std::vector<std::string> names;                                                   \
    planner.params().getParamNames(names);                                            \
    std::cout << NAME << "\n";                                                        \
    for (const auto& name : names) std::cout << NAME << " " << name << "\n";          \
  }
  PLANNER("AnytimePathShortening", AnytimePathShortening)
  PLANNER("BFMT", BFMT)
  PLANNER("BiEST", BiEST)
  PLANNER("BiTRRT", BiTRRT)
  PLANNER("BKPIECE", BKPIECE1)
  PLANNER("EST", EST)
  PLANNER("FMT", FMT)
  PLANNER("KPIECE", KPIECE1)
  PLANNER("LazyPRM", LazyPRM)
  PLANNER("LazyPRMstar", LazyPRMstar)
  PLANNER("LazyRRT", LazyRRT)
  PLANNER("LBKPIECE", LBKPIECE1)
  PLANNER("LBTRRT", LBTRRT)
  PLANNER("PDST", PDST)
  PLANNER("PRM", PRM)
  PLANNER("PRMstar", PRMstar)
  PLANNER("ProjEST", ProjEST)
  PLANNER("RRT", RRT)
  PLANNER("RRTConnect", RRTConnect)
  PLANNER("RRTstar", RRTstar)
  PLANNER("SBL", SBL)
  PLANNER("SPARS", SPARS)
  PLANNER("SPARStwo", SPARStwo)
  PLANNER("STRIDE", STRIDE)
  PLANNER("TRRT", TRRT)
}
