#ifndef ROBOTSYSTEM_HPP
#define ROBOTSYSTEM_HPP

class RobotSystem
{
public:
    void init();
    void spin();

private:
    void init_transport();
    void init_hardware();
    void init_ros();
};

#endif // ROBOTSYSTEM_HPP