#include "RobotSystem.hpp"

RobotSystem robot;

int main()
{
    robot.init();
    robot.spin();
    return 0;
}