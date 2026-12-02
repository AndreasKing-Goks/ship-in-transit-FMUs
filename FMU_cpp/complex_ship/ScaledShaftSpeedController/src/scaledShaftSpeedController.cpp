#include "modelName.h"
#include "systemBase.h"
#include SYSTEM_HEADER
#include "guid.h"

#include <algorithm>
#include <cmath>
#include <iostream>

MODEL_IDENTIFIER::MODEL_IDENTIFIER(std::shared_ptr<LoggerBase> _logger, std::string _location)
    : SystemBaseWithSolvers(_logger, _location)
{
    author      = "Andreas R.G. Sitorus, Etienne Purcell";
    description = "PI-Based Shaft Speed Controller C++ FMU Implementation";
    version     = MODEL_VERSION;
    name        = MODELNAME;
    identifier  = MODEL_IDENTIFIER_STR;
    guid        = fmuGUID;

    // No built-in solver: do_step() does the work
    solverType = "None";
    printInfo  = false;

    // Registration
    // PI Parameters
    RegisterReal(kp, "kp", 0.0, ScalarVariable::Type::TunableParameter);
    RegisterReal(ki, "ki", 0.0, ScalarVariable::Type::TunableParameter);
    // fmicpp 0.5 registers Type::TunableParameter as fixed, so set it again here
    variability["kp"] = ScalarVariable::Variability::Tunable;
    variability["ki"] = ScalarVariable::Variability::Tunable;

    RegisterReal(rated_speed_main_engine_rpm,                  "rated_speed_main_engine_rpm",                  0.0);
    RegisterReal(gear_ratio_between_main_engine_and_propeller, "gear_ratio_between_main_engine_and_propeller", 0.0);
    RegisterReal(idle_rpm_fraction,                            "idle_rpm_fraction",                            0.0);

    // Internal Variables (hidden, but saved with the FMU state)
    RegisterInternal(error_i, "error_i", 0.0);

    // Input
    RegisterInput(desired_ship_speed,  "desired_ship_speed",  0.0);
    RegisterInput(measured_ship_speed, "measured_ship_speed", 0.0);

    RegisterInput(colav_speed_reduction_factor, "colav_speed_reduction_factor", 1.0);

    // Output
    RegisterOutput(shaft_speed_cmd_rpm, "shaft_speed_cmd_rpm", 0.0);
}

// Saturate the input val such that it remains between "low" and "hi"
static double sat(double val, double low, double hi)
{
    return std::max(low, std::min(val, hi));
}

// Same as np.interp(x, xp, fp) for increasing xp, including how numpy picks the segment
// and computes the value, so the result is the same to the last bit.
static double interp(double x, const double* xp, const double* fp, int n)
{
    if (x > xp[n - 1])
    {
        return fp[n - 1];
    }
    if (x < xp[0])
    {
        return fp[0];
    }

    // Segment j with xp[j] <= x < xp[j + 1]
    int j = 0;
    while (j < n - 1 && xp[j + 1] <= x)
    {
        j += 1;
    }
    if (j == n - 1 || xp[j] == x)
    {
        return fp[j];
    }

    double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    double value = slope * (x - xp[j]) + fp[j];
    if (std::isnan(value))
    {
        value = slope * (x - xp[j + 1]) + fp[j + 1];
        if (std::isnan(value) && fp[j] == fp[j + 1])
        {
            value = fp[j];
        }
    }
    return value;
}

double MODEL_IDENTIFIER::map_speed_to_rpm(double desired_ship_speed, double shaft_speed_floor_rpm)
{
    // Testing data
    const double rpm_data[9] = { 66, 100, 200, 300, 400, 450, 500, 600, 660};
    const double v_data[9]   = {0.18, 0.407, 1.533, 3.168, 5.14, 6.2, 6.72, 6.72, 6.72};

    // Remove saturated data
    double rpm_lin[9];
    double v_lin[9];
    int n = 0;
    for (int i = 0; i < 9; i++)
    {
        if (v_data[i] < 6.72)
        {
            rpm_lin[n] = rpm_data[i];
            v_lin[n]   = v_data[i];
            n += 1;
        }
    }

    // Get the feed forward rpm by interpolating the testing data at the desired ship speed,
    // not below the floor shaft speed
    double rpm_cmd_ff = interp(desired_ship_speed, v_lin, rpm_lin, n);
    return std::max(rpm_cmd_ff, shaft_speed_floor_rpm);
}

void MODEL_IDENTIFIER::do_step(double current_time, double step_size)
{
    try
    {
        // Max shaft speed
        double shaft_speed_max_rpm   = 1.1 * rated_speed_main_engine_rpm * gear_ratio_between_main_engine_and_propeller;
        double shaft_speed_floor_rpm = idle_rpm_fraction * shaft_speed_max_rpm;   // Floor shaft speed ~ 10 % max rpm

        // Get PI rpm command (Also implement COLAV speed reduction)
        double desired_ship_speed_reduced = desired_ship_speed * colav_speed_reduction_factor;
        double error      = desired_ship_speed_reduced - measured_ship_speed;
        double rpm_cmd_p  = kp * error;
        double rpm_cmd_i  = ki * error_i;
        double rpm_cmd_pi = rpm_cmd_p + rpm_cmd_i;

        // Get feedforward rpm command (from the reduced desired ship speed)
        double rpm_cmd_ff = map_speed_to_rpm(desired_ship_speed_reduced, shaft_speed_floor_rpm);

        // Get the unsaturated rpm command
        double rpm_cmd_unsat = rpm_cmd_ff + rpm_cmd_pi;

        // Saturate the rpm command
        double rpm_cmd_sat = sat(rpm_cmd_unsat, 0.0, shaft_speed_max_rpm);

        // Anti-windup
        bool saturated_high = (rpm_cmd_sat >= shaft_speed_max_rpm - 1e-9);
        bool saturated_low  = (rpm_cmd_sat <= shaft_speed_floor_rpm + 1e-9);

        // If high-saturated and error wants to increase command further -> don't integrate.
        // If low-saturated and error wants to decrease command further -> don't integrate.
        bool pushing_further_high = saturated_high && (error > 0.0);
        bool pushing_further_low  = saturated_low  && (error < 0.0);

        // If command IS saturated, do not integrate the error
        if (!(pushing_further_high || pushing_further_low))
        {
            error_i += error * step_size;
        }

        // Output
        shaft_speed_cmd_rpm = rpm_cmd_sat;
    }
    catch (const std::exception& e)
    {
        // IMPORTANT: do not crash host
        std::cout << "[ShaftSpeedController] ERROR t=" << current_time << " dt=" << step_size << ": " << e.what() << std::endl;

        // Freeze dynamics safely (keep last state/outputs)
        shaft_speed_cmd_rpm = 0.0;
    }
}

void MODEL_IDENTIFIER::DoStep(const double globalTime)
{
    do_step(time, globalTime - time);
    SystemBaseWithSolvers::DoStep(globalTime);
}
