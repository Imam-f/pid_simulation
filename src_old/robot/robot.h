#pragma once
#include <stdlib.h>

class Robot {
public:
    Robot();
    ~Robot();

    void Initialize();
    void Reset();

    void Update(struct RobotState& state);
private:
    struct RobotState;
};
