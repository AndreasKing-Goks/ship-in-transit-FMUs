#ifndef SCALED_SHAFT_SPEED_CONTROLLER_H
#define SCALED_SHAFT_SPEED_CONTROLLER_H
#include "modelName.h"
#include "systemBaseWithSolvers.h"

// Shaft Speed Controller C++ FMU implementation, with the COLAV speed reduction.
// Shaft speed controller based on PI Controller.
// Port of FMU_scripts/complex_ship/shaft_speed_controller_fmu.py (ShaftSpeedController).
// Named ScaledShaftSpeedController here, since FMU_cpp/ship/ already has a ShaftSpeedController.
class MODEL_IDENTIFIER : public SystemBaseWithSolvers
{
public:
    MODEL_IDENTIFIER(std::shared_ptr<LoggerBase> _logger = {}, std::string _location = "");

    // Runs do_step() once per communication step
    void DoStep(const double globalTime) override;

private:
    void do_step(double current_time, double step_size);
    double map_speed_to_rpm(double desired_ship_speed, double shaft_speed_floor_rpm);

    // PI Parameters
    double kp;
    double ki;

    double rated_speed_main_engine_rpm;
    double gear_ratio_between_main_engine_and_propeller;
    double idle_rpm_fraction;

    // Internal Variables
    double error_i;

    // Input
    double desired_ship_speed;
    double measured_ship_speed;

    double colav_speed_reduction_factor;

    // Output
    double shaft_speed_cmd_rpm;
};

#endif
