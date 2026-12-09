#ifndef COLLISION_AVOIDANCE_COLREGS_H
#define COLLISION_AVOIDANCE_COLREGS_H
#include "modelName.h"
#include "systemBaseWithSolvers.h"

#include <string>
#include <vector>

// COLREGS Compliant Simple Collision Avoidance C++ FMU implementation.
// Simple collision avoidance algorithm for up to three target ships, steering through
// a heading offset and a speed reduction factor.
// Port of FMU_scripts/complex_ship/collision_avoidance_colregs_fmu.py
class MODEL_IDENTIFIER : public SystemBaseWithSolvers
{
public:
    MODEL_IDENTIFIER(std::shared_ptr<LoggerBase> _logger = {}, std::string _location = "");

    // Runs do_step() once per communication step
    void DoStep(const double globalTime) override;

private:
    void do_step(double current_time, double step_size);
    void COLREG_situation_assessment(double beta_own_to_tar, double beta_tar_to_own, double range_rate,
                                     double risk_score, const std::string& turning_direction,
                                     int& encounter, int& role, double& heading_offset_deg,
                                     double& speed_reduction_factor,
                                     int held_encounter, int held_role);
    void cpa_on_route(const double r[2], const double v_tar[2], double& tcpa, double& dcpa);
    double predicted_passing_distance(double heading_offset_deg, double speed_factor, const std::vector<int>& targets,
                                      const double p_own[2]);
    int choose_list_action(const std::vector<int>& targets, const double p_own[2]);

    // Parameters
    double soft_heading_offset_deg;     // Soft heading offset deg
    double hard_heading_offset_deg;     // Hard heading offset deg
    double danger_zone_radius;          // 0.5 nautical mile
    double collision_zone_radius;       // Ideally ship length
    int max_target_ship_count;          // Up to three
    double hold_time;                   // Max time for holding one target ship
    double T_lookahead;                 // Soon to collide (second)
    double own_ship_sog_max;            // in m/s
    std::string turning_direction;
    std::string colav_tag;
    double action_list_enabled;         // 1: choose the give-way action from ACTION_LIST, 0: risk-level response
    double safe_passing_distance;       // Predicted passing distance an action from ACTION_LIST must give [m]

    double give_way_low_risk_score;
    double give_way_medium_risk_score;
    double give_way_high_risk_score;
    double give_way_danger_risk_score;
    double stand_on_danger_risk_score;

    // Input
    double own_north;
    double own_east;
    double own_yaw_angle;
    double own_speed_north;
    double own_speed_east;
    double prev_wp_north;       // Own ship route leg, from the mission manager
    double prev_wp_east;
    double next_wp_north;
    double next_wp_east;

    double tar_north[3];        // tar_1_north .. tar_3_north
    double tar_east[3];         // tar_1_east  .. tar_3_east
    double tar_speed_north[3];  // tar_1_speed_north .. tar_3_speed_north
    double tar_speed_east[3];   // tar_1_speed_east  .. tar_3_speed_east

    // Output
    double colav_speed_reduction_factor;
    double colav_heading_offset_deg;
    bool colav_active;
    bool ship_collision;
    int ship_priority_idx;
    int held_encounter_status;
    int held_role_status;

    double beta_own_to_tar[3];  // beta_own_to_tar_1 .. beta_own_to_tar_3
    double beta_tar_to_own[3];
    double tcpa_own_to_tar[3];
    double dcpa_own_to_tar[3];
    double dist_own_to_tar[3];
    double rr_own_to_tar[3];
    double risk_score_tar[3];
    int encounter_wrt_tar[3];
    int role_wrt_tar[3];

    // Internal Variable
    bool prioritize_one_target;
    int held_target_idx;
    double timer;
    // Per target: the encounter and role held from the first avoidance action until the target is past
    int held_encounter_tar[3];  // held_encounter_tar_1 .. held_encounter_tar_3
    int held_role_tar[3];       // held_role_tar_1 .. held_role_tar_3
    int list_action_idx;        // Action from ACTION_LIST being taken, -1 = none
};

#endif
