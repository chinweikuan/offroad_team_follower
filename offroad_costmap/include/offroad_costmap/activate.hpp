#ifndef OFFROAD_COSTMAP__ACTIVATE_HPP_
#define OFFROAD_COSTMAP__ACTIVATE_HPP_

#include <atomic>
#include <chrono>
#include <thread>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"

namespace offroad_costmap
{

// Costmap2DROS::activate() returns only once the map has been updated; with Nav2's own
// loop off (lockstep, ADR 0024) nothing else updates it, so a thread does until it
// returns.
inline void activateWithoutLoop(nav2_costmap_2d::Costmap2DROS & costmap)
{
  std::atomic<bool> active{false};
  std::thread updater([&]() {
      while (!active) {
        costmap.updateMap();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    });
  costmap.activate();
  active = true;
  updater.join();
}

}  // namespace offroad_costmap

#endif  // OFFROAD_COSTMAP__ACTIVATE_HPP_
