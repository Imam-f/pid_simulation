#include <stdlib.h>

class Environment {
public:
    Environment(void* config);
    ~Environment();

    void Initialize();
    void Reset();

    void Update();
    void getState();
private:
    struct EnvironmentState;
};
