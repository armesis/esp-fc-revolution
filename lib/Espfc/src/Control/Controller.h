#pragma once

#include "Model.h"
#include "Control/Rates.h"
#include "Control/AltController.h"

namespace Espfc {

namespace Control {

class Controller
{
  public:
    Controller(Model& model);
    int begin();
    int update();

    void outerLoopRobot();
    void innerLoopRobot();
    void outerLoop();
    void altHoldLoop();
    void innerLoop();

    inline float getTpaFactor() const;
    inline void resetIterm();
    float calculateSetpointRate(int axis, float input);

  private:
    Model& _model;
    Rates _rates;
    Utils::Filter _speedFilter;
    AltController _altController;
};

}

}
