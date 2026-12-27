#pragma once
#include <robot_simulation/types.hpp>
#include <robot_simulation/robot.hpp>
#include <robot_simulation/environment.hpp>

namespace robot_simulation{
    class Controller{
        public:
        virtual ~Controller() = default;
        virtual Velocity calculateVelocity(Robot& robot, Environment& environment, 
            int ray_count) const = 0;
    };
}