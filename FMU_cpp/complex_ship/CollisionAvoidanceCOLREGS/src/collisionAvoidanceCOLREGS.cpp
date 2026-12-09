#include "modelName.h"
#include "systemBase.h"
#include SYSTEM_HEADER
#include "guid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

// Encounter classification (same numbers as the Python encounter_mapping)
static const int ENCOUNTER_NONE       = 0;
static const int ENCOUNTER_OVERTAKING = 1;
static const int ENCOUNTER_HEAD_ON    = 2;
static const int ENCOUNTER_CROSSING   = 3;

// Role classification (same numbers as the Python role_mapping)
static const int ROLE_NONE     = 0;
static const int ROLE_GIVE_WAY = 1;
static const int ROLE_STAND_ON = 2;

static const double STARBOARD = +1.0;
static const double PORT      = -1.0;

MODEL_IDENTIFIER::MODEL_IDENTIFIER(std::shared_ptr<LoggerBase> _logger, std::string _location)
    : SystemBaseWithSolvers(_logger, _location)
{
    author      = "Andreas R.G. Sitorus, Etienne Purcell";
    description = "COLREGS-compliant Collision Avoidance Algorithm C++ FMU Implementation";
    version     = MODEL_VERSION;
    name        = MODELNAME;
    identifier  = MODEL_IDENTIFIER_STR;
    guid        = fmuGUID;

    // No built-in solver: do_step() does the work
    solverType = "None";
    printInfo  = false;

    // Registration
    // Parameters
    RegisterReal(soft_heading_offset_deg, "soft_heading_offset_deg", 30.0,  ScalarVariable::Type::TunableParameter);
    RegisterReal(hard_heading_offset_deg, "hard_heading_offset_deg", 45.0,  ScalarVariable::Type::TunableParameter);
    RegisterReal(danger_zone_radius,      "danger_zone_radius",      926.0, ScalarVariable::Type::TunableParameter);
    RegisterReal(collision_zone_radius,   "collision_zone_radius",   100.0, ScalarVariable::Type::TunableParameter);
    RegisterInteger(max_target_ship_count, "max_target_ship_count", 0);
    RegisterReal(hold_time,               "hold_time",               600.0, ScalarVariable::Type::TunableParameter);
    RegisterReal(T_lookahead,             "T_lookahead",             900.0, ScalarVariable::Type::TunableParameter);
    RegisterReal(own_ship_sog_max,        "own_ship_sog_max",        6.0,   ScalarVariable::Type::TunableParameter);
    RegisterString(turning_direction, "turning_direction", "STARBOARD",               ScalarVariable::Type::TunableParameter);
    RegisterString(colav_tag,         "colav_tag",         "colregs-compliant_colav", ScalarVariable::Type::TunableParameter);
    RegisterReal(action_list_enabled,   "action_list_enabled",   0.0,   ScalarVariable::Type::TunableParameter);
    RegisterReal(safe_passing_distance, "safe_passing_distance", 926.0, ScalarVariable::Type::TunableParameter);

    RegisterReal(give_way_low_risk_score,    "give_way_low_risk_score",    0.6,  ScalarVariable::Type::TunableParameter);
    RegisterReal(give_way_medium_risk_score, "give_way_medium_risk_score", 0.75, ScalarVariable::Type::TunableParameter);
    RegisterReal(give_way_high_risk_score,   "give_way_high_risk_score",   0.85, ScalarVariable::Type::TunableParameter);
    RegisterReal(give_way_danger_risk_score, "give_way_danger_risk_score", 0.95, ScalarVariable::Type::TunableParameter);
    RegisterReal(stand_on_danger_risk_score, "stand_on_danger_risk_score", 0.95, ScalarVariable::Type::TunableParameter);

    // fmicpp 0.5 registers Type::TunableParameter as fixed, so set it again here
    for (const char* tunable : {"soft_heading_offset_deg", "hard_heading_offset_deg", "danger_zone_radius",
                                "collision_zone_radius", "hold_time", "T_lookahead", "own_ship_sog_max",
                                "turning_direction", "colav_tag", "action_list_enabled", "safe_passing_distance",
                                "give_way_low_risk_score",
                                "give_way_medium_risk_score", "give_way_high_risk_score",
                                "give_way_danger_risk_score", "stand_on_danger_risk_score"})
    {
        variability[tunable] = ScalarVariable::Variability::Tunable;
    }

    // Input
    RegisterInput(own_north,       "own_north",       0.0);
    RegisterInput(own_east,        "own_east",        0.0);
    RegisterInput(own_yaw_angle,   "own_yaw_angle",   0.0);
    RegisterInput(own_speed_north, "own_speed_north", 0.0);
    RegisterInput(own_speed_east,  "own_speed_east",  0.0);
    RegisterInput(prev_wp_north,   "prev_wp_north",   0.0);
    RegisterInput(prev_wp_east,    "prev_wp_east",    0.0);
    RegisterInput(next_wp_north,   "next_wp_north",   0.0);
    RegisterInput(next_wp_east,    "next_wp_east",    0.0);

    // For each ship, set the initial position to be far away, facing north, and static
    for (int i = 1; i < 4; i++)
    {
        std::string tar = "tar_" + std::to_string(i);
        RegisterInput(tar_north[i - 1],       tar + "_north",       1e9);
        RegisterInput(tar_east[i - 1],        tar + "_east",        1e9);
        RegisterInput(tar_speed_north[i - 1], tar + "_speed_north", 0.0);
        RegisterInput(tar_speed_east[i - 1],  tar + "_speed_east",  0.0);
    }

    // Output
    RegisterOutput(colav_speed_reduction_factor, "colav_speed_reduction_factor", 1.0);
    RegisterOutput(colav_heading_offset_deg,     "colav_heading_offset_deg",     0.0);
    RegisterOutput(ship_priority_idx,            "ship_priority_idx",            -1);
    RegisterOutput(colav_active,                 "colav_active",                 false);
    RegisterOutput(ship_collision,               "ship_collision",               false);
    RegisterOutput(held_encounter_status,        "held_encounter_status",        0);
    RegisterOutput(held_role_status,             "held_role_status",             0);

    for (int i = 1; i < 4; i++)
    {
        std::string own_to_tar = "_own_to_tar_" + std::to_string(i);
        std::string tar        = "_tar_" + std::to_string(i);
        RegisterOutput(beta_own_to_tar[i - 1],   "beta" + own_to_tar,                     0.0);
        RegisterOutput(beta_tar_to_own[i - 1],   "beta_tar_to_own_" + std::to_string(i),  0.0);
        RegisterOutput(tcpa_own_to_tar[i - 1],   "tcpa" + own_to_tar,                     0.0);
        RegisterOutput(dcpa_own_to_tar[i - 1],   "dcpa" + own_to_tar,                     0.0);
        RegisterOutput(dist_own_to_tar[i - 1],   "dist" + own_to_tar,                     0.0);
        RegisterOutput(rr_own_to_tar[i - 1],     "rr" + own_to_tar,                       0.0);
        RegisterOutput(risk_score_tar[i - 1],    "risk_score" + tar,                      0.0);
        RegisterOutput(encounter_wrt_tar[i - 1], "encounter_wrt" + tar,                   0);
        RegisterOutput(role_wrt_tar[i - 1],      "role_wrt" + tar,                        0);
    }

    // Internal Variable (hidden, but saved with the FMU state)
    RegisterInternal(prioritize_one_target, "prioritize_one_target", false);
    RegisterInternal(held_target_idx,       "held_target_idx",       0);
    RegisterInternal(timer,                 "timer",                 0.0);
    for (int i = 1; i < 4; i++)
    {
        RegisterInternal(held_encounter_tar[i - 1], "held_encounter_tar_" + std::to_string(i), ENCOUNTER_NONE);
        RegisterInternal(held_role_tar[i - 1],      "held_role_tar_" + std::to_string(i),      ROLE_NONE);
    }
    RegisterInternal(list_action_idx, "list_action_idx", -1);
}

// Same as Python: (a + pi) % (2*pi) - pi.
// Python's % keeps the sign of 2*pi, so a negative result from fmod is moved up by 2*pi.
static double wrap_to_pi(double a)
{
    const double pi = std::numbers::pi;
    double m = std::fmod(a + pi, 2 * pi);
    if (m < 0.0)
    {
        m += 2 * pi;
    }
    return m - pi;
}

// Same as np.clip for one value (a NaN stays NaN)
static double clip(double val, double low, double hi)
{
    return std::min(std::max(val, low), hi);
}

// Same as np.dot for two 2D vectors
static double dot2(const double a[2], const double b[2])
{
    return a[0] * b[0] + a[1] * b[1];
}

// Same as np.rad2deg
static double rad2deg(double rad) { return rad * (180.0 / std::numbers::pi); }

// Give-way actions, least drastic first: starboard turn from the route course [deg] and speed factor
static const int ACTION_COUNT = 7;
static const double ACTION_LIST[ACTION_COUNT][2] = {
    {30.0, 1.0}, {30.0, 0.5}, {60.0, 1.0}, {60.0, 0.5}, {90.0, 1.0}, {90.0, 0.5}, {60.0, 0.0}};

double MODEL_IDENTIFIER::predicted_passing_distance(double heading_offset_deg, double speed_factor,
                                                    const std::vector<int>& targets, const double p_own[2])
{
    // Smallest predicted passing distance to the targets if the own ship sailed the route course plus
    // the heading offset, at its cruise speed times the speed factor, and every target kept its course and speed
    double leg[2] = {next_wp_north - prev_wp_north, next_wp_east - prev_wp_east};
    double route  = (std::hypot(leg[0], leg[1]) < 1e-6) ? own_yaw_angle : std::atan2(leg[1], leg[0]);
    double course = route + heading_offset_deg * (std::numbers::pi / 180.0);
    double speed  = own_ship_sog_max * speed_factor;
    double v_own[2] = {speed * std::cos(course), speed * std::sin(course)};

    double passing = std::numeric_limits<double>::infinity();
    for (int i : targets)
    {
        double r[2] = {tar_north[i] - p_own[0], tar_east[i] - p_own[1]};
        double v[2] = {tar_speed_north[i] - v_own[0], tar_speed_east[i] - v_own[1]};
        double v_norm_sq = dot2(v, v);
        double tcpa = (v_norm_sq < 1e-6) ? 0.0 : std::max(0.0, -dot2(r, v) / v_norm_sq);
        double r_cpa[2] = {r[0] + v[0] * tcpa, r[1] + v[1] * tcpa};
        passing = std::min(passing, std::sqrt(dot2(r_cpa, r_cpa)));
    }
    return passing;
}

int MODEL_IDENTIFIER::choose_list_action(const std::vector<int>& targets, const double p_own[2])
{
    // Keep the current action while it still gives the safe passing distance. Otherwise take the
    // first later action that does, or, if none does, the later action with the largest passing distance.
    double passing[ACTION_COUNT];
    for (int k = 0; k < ACTION_COUNT; k++)
    {
        passing[k] = predicted_passing_distance(ACTION_LIST[k][0], ACTION_LIST[k][1], targets, p_own);
    }
    int current = list_action_idx;
    if (current >= 0 && passing[current] >= safe_passing_distance)
    {
        return current;
    }
    for (int k = current + 1; k < ACTION_COUNT; k++)
    {
        if (passing[k] >= safe_passing_distance)
        {
            return k;
        }
    }
    // Same as Python max(range(start, n), key=passing): the first of equal distances is kept
    int best = std::max(current, 0);
    for (int k = best; k < ACTION_COUNT; k++)
    {
        if (passing[k] > passing[best])
        {
            best = k;
        }
    }
    return best;
}

void MODEL_IDENTIFIER::cpa_on_route(const double r[2], const double v_tar[2], double& tcpa, double& dcpa)
{
    // TCPA and DCPA to a target if the own ship sailed along its route from here, at its
    // current speed. These do not change when the own ship turns to avoid the target.
    double v_own[2] = {own_speed_north, own_speed_east};
    double speed    = std::sqrt(dot2(v_own, v_own));
    double leg[2]   = {next_wp_north - prev_wp_north, next_wp_east - prev_wp_east};
    double course;
    if (std::hypot(leg[0], leg[1]) < 1e-6)
    {
        course = own_yaw_angle;  // No route leg yet
    }
    else
    {
        course = std::atan2(leg[1], leg[0]);
    }
    double v[2] = {v_tar[0] - speed * std::cos(course), v_tar[1] - speed * std::sin(course)};

    double v_norm_sq = dot2(v, v);
    if (v_norm_sq < 1e-6)
    {
        tcpa = std::numeric_limits<double>::quiet_NaN();
        dcpa = std::sqrt(dot2(r, r));
        return;
    }
    tcpa = -dot2(r, v) / v_norm_sq;
    double r_cpa[2] = {r[0] + v[0] * tcpa, r[1] + v[1] * tcpa};
    dcpa = std::sqrt(dot2(r_cpa, r_cpa));
}

void MODEL_IDENTIFIER::COLREG_situation_assessment(double beta_own_to_tar, double beta_tar_to_own, double range_rate,
                                                   double risk_score, const std::string& turning_direction,
                                                   int& encounter, int& role, double& heading_offset_deg,
                                                   double& speed_reduction_factor,
                                                   int held_encounter, int held_role)
{
    // Conditions
    double beta_own_to_tar_deg = rad2deg(beta_own_to_tar);
    double beta_tar_to_own_deg = rad2deg(beta_tar_to_own);
    bool closing               = range_rate < 0.0;
    bool own_is_overtaking_tar = (std::isfinite(beta_tar_to_own_deg)
                                  && std::abs(beta_tar_to_own_deg) > 112.5
                                  && closing);                                              // Own ship is behind and closing in
    bool tar_is_overtaking_own = (std::isfinite(beta_own_to_tar_deg)
                                  && std::abs(beta_own_to_tar_deg) > 112.5
                                  && closing);                                              // Target ship is behind and closing in
    bool is_head_on       = std::abs(beta_own_to_tar_deg) < 5.0 && std::abs(beta_tar_to_own_deg) < 5.0;  // Frontal encounter
    bool tar_on_starboard = beta_own_to_tar_deg >= 0.0 && beta_own_to_tar_deg <= 112.5;    // Target on starboard. 0 deg points North, CW
    bool tar_on_port      = beta_own_to_tar_deg < 0.0 && beta_own_to_tar_deg >= -112.5;    // Target on port. 0 deg points North, CW

    // A held target keeps the encounter and role it had when the avoidance started, so the
    // own ship's turn cannot change them
    if (held_role != ROLE_NONE)
    {
        own_is_overtaking_tar = held_encounter == ENCOUNTER_OVERTAKING && held_role == ROLE_GIVE_WAY;
        tar_is_overtaking_own = held_encounter == ENCOUNTER_OVERTAKING && held_role == ROLE_STAND_ON;
        is_head_on            = held_encounter == ENCOUNTER_HEAD_ON;
        tar_on_starboard      = held_encounter == ENCOUNTER_CROSSING && held_role == ROLE_GIVE_WAY;
        tar_on_port           = held_encounter == ENCOUNTER_CROSSING && held_role == ROLE_STAND_ON;
    }

    encounter              = ENCOUNTER_NONE;
    role                   = ROLE_NONE;
    heading_offset_deg     = 0.0;
    speed_reduction_factor = 1.0;

    double direction = (turning_direction == "PORT") ? PORT : STARBOARD;

    // Stand-on emergency action: turn away from the target
    double away_direction = (beta_own_to_tar < 0.0) ? STARBOARD : PORT;

    // Give-way response, the same for overtaking give-way, head-on and crossing give-way
    auto give_way = [&]()
    {
        // Near collision -> STOP, turn hard
        if (risk_score > give_way_danger_risk_score)
        {
            heading_offset_deg     = direction * hard_heading_offset_deg;
            speed_reduction_factor = 0.0;
        }
        // High danger -> Half speed, hard heading offset
        if (give_way_high_risk_score < risk_score && risk_score <= give_way_danger_risk_score)
        {
            heading_offset_deg     = direction * hard_heading_offset_deg;
            speed_reduction_factor = 0.5;
        }
        // Moderate danger -> Full speed, hard heading offset
        else if (give_way_medium_risk_score < risk_score && risk_score <= give_way_high_risk_score)
        {
            heading_offset_deg     = direction * hard_heading_offset_deg;
            speed_reduction_factor = 1.0;
        }
        // Low danger -> Full speed, soft heading offset
        else if (give_way_low_risk_score < risk_score && risk_score <= give_way_medium_risk_score)
        {
            heading_offset_deg     = direction * soft_heading_offset_deg;
            speed_reduction_factor = 1.0;
        }
        // Warning -> Full speed, no heading offset
        else if (risk_score <= give_way_low_risk_score)
        {
            heading_offset_deg     = 0.0;
            speed_reduction_factor = 1.0;
        }
    };

    // Stand-on response, the same for overtaking stand-on and crossing stand-on
    auto stand_on = [&]()
    {
        heading_offset_deg     = 0.0;
        speed_reduction_factor = 1.0;
        // Warning -> Half speed, hard heading offset, away from the target
        if (risk_score > stand_on_danger_risk_score)
        {
            heading_offset_deg     = away_direction * hard_heading_offset_deg;
            speed_reduction_factor = 0.5;
        }
    };

    // Overtaking give-way
    if (own_is_overtaking_tar)
    {
        encounter = ENCOUNTER_OVERTAKING;
        role      = ROLE_GIVE_WAY;
        give_way();
    }
    // Overtaking stand-on
    else if (tar_is_overtaking_own)
    {
        encounter = ENCOUNTER_OVERTAKING;
        role      = ROLE_STAND_ON;
        stand_on();
    }
    // Head on
    else if (is_head_on)
    {
        encounter = ENCOUNTER_HEAD_ON;
        role      = ROLE_GIVE_WAY;
        give_way();
    }
    // Crossing give-way
    else if (tar_on_starboard)
    {
        encounter = ENCOUNTER_CROSSING;
        role      = ROLE_GIVE_WAY;
        give_way();
    }
    // Crossing stand-on
    else if (tar_on_port)
    {
        encounter = ENCOUNTER_CROSSING;
        role      = ROLE_STAND_ON;
        stand_on();
    }
}

void MODEL_IDENTIFIER::do_step(double current_time, double step_size)
{
    try
    {
        // To take into account issue with all-zero initial value,
        // Turn off the COLAV during the very first time step
        if (current_time < step_size)
        {
            colav_speed_reduction_factor = 1.0;
            colav_heading_offset_deg     = 0.0;
            colav_active                 = false;
            ship_collision               = false;

            for (int i = 0; i < 3; i++)
            {
                beta_own_to_tar[i] = 0.0;
                beta_tar_to_own[i] = 0.0;
                tcpa_own_to_tar[i] = 0.0;
                dcpa_own_to_tar[i] = 0.0;
                dist_own_to_tar[i] = 0.0;
                rr_own_to_tar[i]   = 0.0;
            }
            return;
        }

        // INITIATE
        const double nan = std::numeric_limits<double>::quiet_NaN();
        double p_own[2] = {own_north, own_east};
        double v_own[2] = {own_speed_north, own_speed_east};

        int c = std::max(0, std::min(max_target_ship_count, 3));

        double beta_own_to_tar_list[3], beta_tar_to_own_list[3];
        double tcpa_list[3], dcpa_list[3], dist_list[3], range_rate_list[3];

        // Compute Relative Bearing (Beta), TCPA, and DCPA, Range Rate
        for (int i = 0; i < c; i++)
        {
            double v_tar[2] = {tar_speed_north[i], tar_speed_east[i]};

            // Relative distance
            double r[2] = {tar_north[i] - p_own[0], tar_east[i] - p_own[1]};

            // RELATIVE VELOCITY
            double v[2] = {v_tar[0] - v_own[0], v_tar[1] - v_own[1]};

            // Relative Bearing Own -> Tar
            double theta_own_to_tar = std::atan2(r[1], r[0]);
            double beta_own         = wrap_to_pi(theta_own_to_tar - own_yaw_angle);
            beta_own_to_tar[i]      = beta_own;
            beta_own_to_tar_list[i] = beta_own;

            // Relative Bearing Tar -> Own
            double target_speed = std::sqrt(dot2(v_tar, v_tar));
            double beta_tar;
            if (target_speed > 1e-3)
            {
                // This assumes that target ship course == target ship heading
                // Which may not be true at all time. But this is for simplification
                double target_course    = std::atan2(v_tar[1], v_tar[0]);
                double theta_tar_to_own = std::atan2(-r[1], -r[0]);
                beta_tar                = wrap_to_pi(theta_tar_to_own - target_course);
            }
            else
            {
                beta_tar = nan;
            }
            beta_tar_to_own[i]      = beta_tar;
            beta_tar_to_own_list[i] = beta_tar;

            // TCPA and DCPA
            double v_norm_sq = dot2(v, v);
            double tcpa, dcpa;

            // If the squared norm of the speed is close to 0
            if (v_norm_sq < 1e-6)
            {
                tcpa = nan;  // Both ships are stationary to each other, signify as nan
                dcpa = std::sqrt(dot2(r, r));
            }
            else
            {
                tcpa = -dot2(r, v) / v_norm_sq;
                double r_cpa[2] = {r[0] + v[0] * tcpa, r[1] + v[1] * tcpa};
                dcpa = std::sqrt(dot2(r_cpa, r_cpa));
            }
            tcpa_own_to_tar[i] = tcpa;
            dcpa_own_to_tar[i] = dcpa;
            tcpa_list[i] = tcpa;
            dcpa_list[i] = dcpa;

            // RANGE RATE
            double dist = std::sqrt(dot2(r, r));
            dist_list[i]       = dist;
            dist_own_to_tar[i] = dist;
            double range_rate;
            if (dist < 1e-6)
            {
                range_rate = 0.0;
            }
            else
            {
                double r_hat[2] = {r[0] / dist, r[1] / dist};
                range_rate = dot2(r_hat, v);
            }
            rr_own_to_tar[i]   = range_rate;
            range_rate_list[i] = range_rate;
        }

        // COLAV DECISION
        // Set the collision status
        ship_collision = false;
        for (int i = 0; i < c; i++)
        {
            if (dist_list[i] <= collision_zone_radius)
            {
                ship_collision = true;  // OUTPUT
            }
        }

        if (ship_collision)
        {
            colav_speed_reduction_factor = 0.0;  // OUTPUT
            colav_heading_offset_deg     = 0.0;  // OUTPUT
            return;
        }

        // Score the threat level for each target ship
        struct Candidate
        {
            double score;
            int i;
        };
        std::vector<Candidate> candidates;
        for (int i = 0; i < c; i++)
        {
            double tcpa = tcpa_list[i];
            double dcpa = dcpa_list[i];
            double rr   = range_rate_list[i];

            // A held target: whether it is past, and whether it is safe to return to the route,
            // is judged as if the own ship sailed along its route, so the avoidance turn itself
            // does not change it. The response follows the risk on the current heading.
            bool held = held_role_tar[i] != ROLE_NONE;
            if (held)
            {
                double r[2]     = {tar_north[i] - p_own[0], tar_east[i] - p_own[1]};
                double v_tar[2] = {tar_speed_north[i], tar_speed_east[i]};
                double tcpa_route, dcpa_route;
                cpa_on_route(r, v_tar, tcpa_route, dcpa_route);
                // Past on the route -> release the target
                if (!(tcpa_route > 0.0))
                {
                    held_encounter_tar[i] = ENCOUNTER_NONE;
                    held_role_tar[i]      = ROLE_NONE;
                    continue;
                }
                // Safe to sail along the route -> no action for this target, but keep holding it
                if (dcpa_route > danger_zone_radius)
                {
                    continue;
                }
                // Opening on the current heading -> no risk, but keep avoiding
                if (!(tcpa > 0.0 && rr < 0.0))
                {
                    candidates.push_back({0.0, i});
                    continue;
                }
            }

            // Colav status
            // Active if there exists target with (in order):
            // dcpa < danger_zone_radius -> If it is going to violate the safety region
            // tcpa > 0                  -> If collision will happen in the future
            // tcpa < T_lookahead        -> If collision will happen soon
            // rr   < 0 (ideally)        -> Ideally is closing in
            // (a held target only needs to be closing in)
            // (A NaN tcpa passes the two tcpa checks, as in Python)
            if (dcpa > danger_zone_radius && !held)
            {
                continue;
            }
            if (tcpa <= 0)
            {
                continue;
            }
            if (tcpa > T_lookahead && !held)
            {
                continue;
            }
            if (rr >= 0)
            {
                continue;
            }

            // Risk score
            double tcpa_score = clip(1.0 - tcpa / T_lookahead, 0.0, 1.0);
            double dcpa_score = clip(1.0 - dcpa / danger_zone_radius, 0.0, 1.0);
            double rr_score   = clip(-rr / own_ship_sog_max, 0.0, 1.0);

            // All coeffs must sum to 1
            double tcpa_coeff = 0.4;
            double dcpa_coeff = 0.4;
            double rr_coeff   = 0.2;
            double score      = (tcpa_coeff * tcpa_score) + (dcpa_coeff * dcpa_score) + (rr_coeff * rr_score);
            candidates.push_back({score, i});
        }

        // OUTPUTS
        colav_active = !candidates.empty();
        // Reset outputs for all targets
        for (int i = 0; i < 3; i++)
        {
            risk_score_tar[i]    = 0.0;
            encounter_wrt_tar[i] = ENCOUNTER_NONE;  // No encounter defined
            role_wrt_tar[i]      = ROLE_NONE;       // No role defined
        }

        // Collected COLAV command, per target index
        double hod_list[3];
        double srf_list[3];
        int enc_list[3];
        int rol_list[3];

        // Then update scores encounter and role
        for (const Candidate& candidate : candidates)
        {
            int i = candidate.i;
            risk_score_tar[i] = candidate.score;

            // Individual encounter classification
            COLREG_situation_assessment(beta_own_to_tar_list[i], beta_tar_to_own_list[i], range_rate_list[i],
                                        candidate.score, turning_direction,
                                        enc_list[i], rol_list[i], hod_list[i], srf_list[i],
                                        held_encounter_tar[i], held_role_tar[i]);

            // A held give-way target keeps at least the soft heading offset until it is safe to
            // return to the route, so a lower risk does not end the avoidance
            if (held_role_tar[i] == ROLE_GIVE_WAY && hod_list[i] == 0.0)
            {
                double direction = (turning_direction == "PORT") ? PORT : STARBOARD;
                hod_list[i]      = direction * soft_heading_offset_deg;
            }

            // Hold the encounter and role from the first avoidance action until the target is past
            if (hod_list[i] != 0.0)
            {
                held_encounter_tar[i] = enc_list[i];
                held_role_tar[i]      = rol_list[i];
            }

            // Individual encounter and role outputs
            encounter_wrt_tar[i] = enc_list[i];
            role_wrt_tar[i]      = rol_list[i];
        }

        // Index Hold Logic
        auto is_still_candidate = [&](int i)
        {
            return (tcpa_list[i] > 0.0) && (range_rate_list[i] < 0.0) && (dcpa_list[i] <= danger_zone_radius);
        };

        // If the prioritized target is no longer a threat, (or the held target index is invalid) release the hold
        if (prioritize_one_target)
        {
            if ((held_target_idx < 0) || (held_target_idx >= c) || (!is_still_candidate(held_target_idx)))
            {
                prioritize_one_target = false;
                timer = 0.0;
            }
        }

        // Get the maximum score, then respons, else do nothing
        if (!candidates.empty())
        {
            // Same as Python max(candidates, key=score): the first of equal scores is kept
            Candidate best = candidates[0];
            for (const Candidate& candidate : candidates)
            {
                if (candidate.score > best.score)
                {
                    best = candidate;
                }
            }
            int idx = best.i;

            // Prioritize one_target if multiple ship in vicinity (and not yet prioritizing one target)
            // Start tracking the target
            if (candidates.size() > 1 && !prioritize_one_target)
            {
                held_target_idx       = idx;
                prioritize_one_target = true;  // PRIORITIZING ONLY HAPPEN WHEN WE HAVE >1 CANDIDATES
                timer                 = 0.0;
            }

            // If prioritize one target use held_target_idx, else use idx
            ship_priority_idx = prioritize_one_target ? held_target_idx : idx;

            // The COLAV command of the best target
            double speed_reduction_factor = srf_list[idx];
            double heading_offset_deg     = hod_list[idx];

            // Give-way action from ACTION_LIST, when any target needs a give-way action
            bool give_way_needed = false;
            std::vector<int> targets;
            for (const Candidate& candidate : candidates)
            {
                targets.push_back(candidate.i);
                if (rol_list[candidate.i] == ROLE_GIVE_WAY && hod_list[candidate.i] != 0.0)
                {
                    give_way_needed = true;
                }
            }
            if (action_list_enabled > 0.5 && give_way_needed)
            {
                list_action_idx          = choose_list_action(targets, p_own);
                double direction         = (turning_direction == "PORT") ? PORT : STARBOARD;
                heading_offset_deg       = direction * ACTION_LIST[list_action_idx][0];
                speed_reduction_factor   = ACTION_LIST[list_action_idx][1];
            }
            else
            {
                list_action_idx = -1;
            }

            // OUTPUTS: the COLAV command, encounter and role of the best target
            colav_speed_reduction_factor = speed_reduction_factor;
            colav_heading_offset_deg     = heading_offset_deg;
            held_encounter_status        = enc_list[idx];
            held_role_status             = rol_list[idx];

            if (prioritize_one_target)
            {
                timer += step_size;
                if (timer >= hold_time)
                {
                    prioritize_one_target = false;
                    timer = 0.0;
                }
            }
        }
        else
        {
            // OUTPUTS
            colav_speed_reduction_factor = 1.0;
            colav_heading_offset_deg     = 0.0;  // OUTPUT
            held_encounter_status        = 0;
            held_role_status             = 0;
            list_action_idx              = -1;

            // No target ship is prioritized
            ship_priority_idx = -1;
        }
    }
    catch (const std::exception& e)
    {
        // IMPORTANT: do not crash host
        std::cout << "[CollisionAvoidanceCOLREGS] ERROR t=" << current_time << " dt=" << step_size << ": " << e.what() << std::endl;

        // Freeze dynamics (keep last state/outputs)
        colav_speed_reduction_factor = 1.0;
        colav_heading_offset_deg     = 0.0;  // OUTPUT
        colav_active                 = false;
        ship_collision               = false;
        held_encounter_status        = 0;
        held_role_status             = 0;
    }
}

void MODEL_IDENTIFIER::DoStep(const double globalTime)
{
    do_step(time, globalTime - time);
    SystemBaseWithSolvers::DoStep(globalTime);
}
