"""
COLREGS Compliant Simple Collision Avoidance Python FMU implementation.
This FMU manages the simple collision avoidance algorithm.

Authors : Andreas R.G. Sitorus
Date    : October 2026
"""

from pythonfmu import Fmi2Causality, Fmi2Slave, Fmi2Variability, Real, Integer, Boolean, String
import numpy as np
import traceback

class CollisionAvoidanceCOLREGS(Fmi2Slave):
    
    author = "Andreas R.G. Sitorus"
    description = "COLREGS-compliant Collision Avoidance Algorithm Python FMU Implementation"
    
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
         
        ## Parameters
        self.soft_heading_offset_deg        = 30            # Soft heading offset deg
        self.hard_heading_offset_deg        = 45            # Hard heading offset deg
        self.danger_zone_radius             = 926.0         # 0.5 nautical mile
        self.collision_zone_radius          = 100.0         # Ideally ship length
        self.max_target_ship_count          = 0             # Up to three
        self.hold_time                      = 600.0         # Max time for holding one target ship
        self.T_lookahead                    = 900.0         # Soon to collide  (second)
        self.own_ship_sog_max               = 6.0           # in m/s
        self.turning_direction              = "STARBOARD"
        self.colav_tag                      = "colregs-compliant_colav"
        self.action_list_enabled            = 0.0           # 1: choose the give-way action from ACTION_LIST, 0: risk-level response
        self.safe_passing_distance          = 926.0         # [m] predicted passing distance an action from ACTION_LIST must give

        self.give_way_low_risk_score        = 0.6
        self.give_way_medium_risk_score     = 0.75
        self.give_way_high_risk_score       = 0.85
        self.give_way_danger_risk_score     = 0.95
        self.stand_on_danger_risk_score     = 0.95
        
        ## Input
        self.own_north                      = 0.0
        self.own_east                       = 0.0
        self.own_yaw_angle                  = 0.0
        self.own_speed_north                = 0.0
        self.own_speed_east                 = 0.0
        self.prev_wp_north                  = 0.0           # Own ship route leg, from the mission manager
        self.prev_wp_east                   = 0.0
        self.next_wp_north                  = 0.0
        self.next_wp_east                   = 0.0

        for i in range(1,4):
            # For each ship, set the initial position to be far away, facing north, and static
            setattr(self, f"tar_{i}_north", 1e9)
            setattr(self, f"tar_{i}_east", 1e9)
            setattr(self, f"tar_{i}_speed_north", 0.0)
            setattr(self, f"tar_{i}_speed_east", 0.0)
        
        ## Output
        self.colav_speed_reduction_factor   = 1.0 
        self.colav_heading_offset_deg       = 0.0 # OUTPUT
        self.colav_active                   = False
        self.ship_collision                 = False
        self.ship_priority_idx              = -1
        self.held_encounter_status          = 0
        self.held_role_status               = 0
        
        for i in range (1,4):
            setattr(self, f"beta_own_to_tar_{i}", 0.0)
            setattr(self, f"beta_tar_to_own_{i}", 0.0)
            setattr(self, f"tcpa_own_to_tar_{i}", 0.0)
            setattr(self, f"dcpa_own_to_tar_{i}", 0.0)
            setattr(self, f"dist_own_to_tar_{i}", 0.0)
            setattr(self, f"rr_own_to_tar_{i}", 0.0)
            setattr(self, f"risk_score_tar_{i}", 0.0)
            setattr(self, f"encounter_wrt_tar_{i}", 0)
            setattr(self, f"role_wrt_tar_{i}", 0)
        
        # Internal Variable
        self.prioritize_one_target          = False
        self.held_target_idx                = 0
        self.timer                          = 0.0
        # Per target: the encounter and role held from the first avoidance action until the target is past
        self.held_encounter_tar             = ["None", "None", "None"]
        self.held_role_tar                  = ["None", "None", "None"]
        self.list_action_idx                = -1            # Action from ACTION_LIST being taken, -1 = none
        self.STARBOARD                      = +1.0
        self.PORT                           = -1.0
        
        ## Registration
        # Parameters
        self.register_variable(Real("soft_heading_offset_deg", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("hard_heading_offset_deg", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("danger_zone_radius", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("collision_zone_radius", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Integer("max_target_ship_count", causality=Fmi2Causality.parameter, variability=Fmi2Variability.fixed))
        self.register_variable(Real("hold_time", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("T_lookahead", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("own_ship_sog_max", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(String("turning_direction", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(String("colav_tag", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("action_list_enabled", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("safe_passing_distance", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))

        self.register_variable(Real("give_way_low_risk_score", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("give_way_medium_risk_score", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("give_way_high_risk_score", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("give_way_danger_risk_score", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        self.register_variable(Real("stand_on_danger_risk_score", causality=Fmi2Causality.parameter, variability=Fmi2Variability.tunable))
        
        # Input        
        self.register_variable(Real("own_north", causality=Fmi2Causality.input))
        self.register_variable(Real("own_east", causality=Fmi2Causality.input))
        self.register_variable(Real("own_yaw_angle", causality=Fmi2Causality.input))
        self.register_variable(Real("own_speed_north", causality=Fmi2Causality.input))
        self.register_variable(Real("own_speed_east", causality=Fmi2Causality.input))
        self.register_variable(Real("prev_wp_north", causality=Fmi2Causality.input))
        self.register_variable(Real("prev_wp_east", causality=Fmi2Causality.input))
        self.register_variable(Real("next_wp_north", causality=Fmi2Causality.input))
        self.register_variable(Real("next_wp_east", causality=Fmi2Causality.input))

        for i in range(1,4):
            self.register_variable(Real(f"tar_{i}_north", causality=Fmi2Causality.input))
            self.register_variable(Real(f"tar_{i}_east", causality=Fmi2Causality.input))
            self.register_variable(Real(f"tar_{i}_speed_north", causality=Fmi2Causality.input))
            self.register_variable(Real(f"tar_{i}_speed_east", causality=Fmi2Causality.input))    
        
        # Output
        self.register_variable(Real("colav_speed_reduction_factor", causality=Fmi2Causality.output))
        self.register_variable(Real("colav_heading_offset_deg", causality=Fmi2Causality.output))
        self.register_variable(Integer("ship_priority_idx", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
        self.register_variable(Boolean("colav_active", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
        self.register_variable(Boolean("ship_collision", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
        self.register_variable(Integer("held_encounter_status", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
        self.register_variable(Integer("held_role_status", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
        
        for i in range(1,4):
            self.register_variable(Real(f"beta_own_to_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"beta_tar_to_own_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"tcpa_own_to_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"dcpa_own_to_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"dist_own_to_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"rr_own_to_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Real(f"risk_score_tar_{i}", causality=Fmi2Causality.output))
            self.register_variable(Integer(f"encounter_wrt_tar_{i}", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))
            self.register_variable(Integer(f"role_wrt_tar_{i}", causality=Fmi2Causality.output, variability=Fmi2Variability.discrete))


    def _wrap_to_pi(self, a):
        return (a + np.pi) % (2*np.pi) - np.pi
    
    
    # Give-way actions, least drastic first: (starboard turn from the route course [deg], speed factor)
    ACTION_LIST = [(30.0, 1.0), (30.0, 0.5), (60.0, 1.0), (60.0, 0.5), (90.0, 1.0), (90.0, 0.5), (60.0, 0.0)]


    def predicted_passing_distance(self, heading_offset_deg, speed_factor, targets, p_own, p_tar_list, v_tar_list):
        # Smallest predicted passing distance to the targets if the own ship sailed the route course plus
        # the heading offset, at its cruise speed times the speed factor, and every target kept its course and speed
        leg_north   = self.next_wp_north - self.prev_wp_north
        leg_east    = self.next_wp_east - self.prev_wp_east
        route       = self.own_yaw_angle if np.hypot(leg_north, leg_east) < 1e-6 else np.arctan2(leg_east, leg_north)
        course      = route + np.deg2rad(heading_offset_deg)
        v_own       = self.own_ship_sog_max * speed_factor * np.array([np.cos(course), np.sin(course)])

        passing = np.inf
        for i in targets:
            r = p_tar_list[i] - p_own
            v = v_tar_list[i] - v_own
            v_norm_sq = np.dot(v, v)
            tcpa = 0.0 if v_norm_sq < 1e-6 else max(0.0, - np.dot(r, v) / v_norm_sq)
            passing = min(passing, np.linalg.norm(r + v * tcpa))
        return passing


    def choose_list_action(self, targets, p_own, p_tar_list, v_tar_list):
        # Keep the current action while it still gives the safe passing distance. Otherwise take the
        # first later action that does, or, if none does, the later action with the largest passing distance.
        passing = [self.predicted_passing_distance(offset, factor, targets, p_own, p_tar_list, v_tar_list)
                   for offset, factor in self.ACTION_LIST]
        current = self.list_action_idx
        if current >= 0 and passing[current] >= self.safe_passing_distance:
            return current
        for k in range(current + 1, len(self.ACTION_LIST)):
            if passing[k] >= self.safe_passing_distance:
                return k
        start = max(current, 0)
        return max(range(start, len(self.ACTION_LIST)), key=lambda k: passing[k])


    def cpa_on_route(self, r, v_tar):
        # TCPA and DCPA to a target if the own ship sailed along its route from here, at its
        # current speed. These do not change when the own ship turns to avoid the target.
        speed       = np.linalg.norm([self.own_speed_north, self.own_speed_east])
        leg_north   = self.next_wp_north - self.prev_wp_north
        leg_east    = self.next_wp_east - self.prev_wp_east
        if np.hypot(leg_north, leg_east) < 1e-6:
            course  = self.own_yaw_angle        # No route leg yet
        else:
            course  = np.arctan2(leg_east, leg_north)
        v           = v_tar - speed * np.array([np.cos(course), np.sin(course)])

        v_norm_sq   = np.dot(v, v)
        if v_norm_sq < 1e-6:
            return np.nan, np.linalg.norm(r)
        tcpa        = - np.dot(r, v) / v_norm_sq
        return tcpa, np.linalg.norm(r + v * tcpa)


    def COLREG_situation_assessment(self, beta_own_to_tar, beta_tar_to_own, range_rate, risk_score, turning_direction:String="STARBOARD",
                                    held_encounter="None", held_role="None"):
        # Conditions
        beta_own_to_tar_deg         = np.rad2deg(beta_own_to_tar)
        beta_tar_to_own_deg         = np.rad2deg(beta_tar_to_own)
        closing                     = range_rate < 0.0
        own_is_overtaking_tar       = (np.isfinite(beta_tar_to_own_deg)
                                       and np.abs(beta_tar_to_own_deg) > 112.5 
                                       and closing)                                                             # Own ship is behind and closing in
        tar_is_overtaking_own       = (np.isfinite(beta_own_to_tar_deg)
                                       and np.abs(beta_own_to_tar_deg) > 112.5 
                                       and closing)                                                             # Target ship is behind and closing in
        is_head_on                  = np.abs(beta_own_to_tar_deg) < 5.0 and np.abs(beta_tar_to_own_deg) < 5.0   # Frontal encounter
        tar_on_starboard            = beta_own_to_tar_deg >= 0.0 and beta_own_to_tar_deg <= 112.5               # Target on starboard. O deg points North, CW
        tar_on_port                 = beta_own_to_tar_deg < 0.0 and beta_own_to_tar_deg >= -112.5               # Target on port. O deg points North, CW
        
        # A held target keeps the encounter and role it had when the avoidance started, so the
        # own ship's turn cannot change them
        if held_role != "None":
            own_is_overtaking_tar   = held_encounter == "OVERTAKING" and held_role == "GIVE_WAY"
            tar_is_overtaking_own   = held_encounter == "OVERTAKING" and held_role == "STAND_ON"
            is_head_on              = held_encounter == "HEAD_ON"
            tar_on_starboard        = held_encounter == "CROSSING" and held_role == "GIVE_WAY"
            tar_on_port             = held_encounter == "CROSSING" and held_role == "STAND_ON"

        encounter                   = "None"
        role                        = "None"
        heading_offset_deg          = 0.0
        speed_reduction_factor      = 1.0
        
        if turning_direction == "PORT":
            direction       = self.PORT
        else:
            direction       = self.STARBOARD

        # Stand-on emergency action: turn away from the target
        away_direction      = self.STARBOARD if beta_own_to_tar < 0.0 else self.PORT

        # Overtaking give-way
        if own_is_overtaking_tar:
            encounter               = "OVERTAKING"
            role                    = "GIVE_WAY"
            # Near collision -> STOP, turn hard
            if risk_score > self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.0
            # High danger -> Half speed, hard heading offset
            if self.give_way_high_risk_score < risk_score <= self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.5
            # Moderate danger -> Full speed, hard heading offset
            elif self.give_way_medium_risk_score < risk_score <= self.give_way_high_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Low danger -> Full speed, soft heading offset
            elif self.give_way_low_risk_score < risk_score <= self.give_way_medium_risk_score:
                heading_offset_deg      = direction * self.soft_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Warning -> Full speed, no heading offset
            elif risk_score <= self.give_way_low_risk_score:
                heading_offset_deg      = 0.0
                speed_reduction_factor  = 1.0
        
        # Overtaking stand-on
        elif tar_is_overtaking_own:
            encounter               = "OVERTAKING"
            role                    = "STAND_ON"
            heading_offset_deg      = 0.0
            speed_reduction_factor  = 1.0
            # Warning -> Half speed, hard heading offset, away from the target
            if risk_score > self.stand_on_danger_risk_score:
                heading_offset_deg      = away_direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.5

        # Head on
        elif is_head_on:
            encounter               = "HEAD_ON"
            role                    = "GIVE_WAY"
            # Near collision -> STOP, turn hard
            if risk_score > self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.0
            # High danger -> Half speed, hard heading offset
            if self.give_way_high_risk_score < risk_score <= self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.5
            # Moderate danger -> Full speed, hard heading offset
            elif self.give_way_medium_risk_score < risk_score <= self.give_way_high_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Low danger -> Full speed, soft heading offset
            elif self.give_way_low_risk_score < risk_score <= self.give_way_medium_risk_score:
                heading_offset_deg      = direction * self.soft_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Warning -> Full speed, no heading offset
            elif risk_score <= self.give_way_low_risk_score:
                heading_offset_deg      = 0.0
                speed_reduction_factor  = 1.0
            
        # Crossing give-way
        elif tar_on_starboard:
            encounter               = "CROSSING"
            role                    = "GIVE_WAY"
            # Near collision -> STOP, turn hard
            if risk_score > self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.0
            # High danger -> Half speed, hard heading offset
            if self.give_way_high_risk_score < risk_score <= self.give_way_danger_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.5
            # Moderate danger -> Full speed, hard heading offset
            elif self.give_way_medium_risk_score < risk_score <= self.give_way_high_risk_score:
                heading_offset_deg      = direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Low danger -> Full speed, soft heading offset
            elif self.give_way_low_risk_score < risk_score <= self.give_way_medium_risk_score:
                heading_offset_deg      = direction * self.soft_heading_offset_deg
                speed_reduction_factor  = 1.0
            # Warning -> Full speed, no heading offset
            elif risk_score <= self.give_way_low_risk_score:
                heading_offset_deg      = 0.0
                speed_reduction_factor  = 1.0
        
        # Crossing stand-on
        elif tar_on_port:
            encounter               = "CROSSING"
            role                    = "STAND_ON"
            heading_offset_deg      = 0.0
            speed_reduction_factor  = 1.0
            # Warning -> Half speed, hard heading offset, away from the target
            if risk_score > self.stand_on_danger_risk_score:
                heading_offset_deg      = away_direction * self.hard_heading_offset_deg
                speed_reduction_factor  = 0.5
            
        return encounter, role, heading_offset_deg, speed_reduction_factor
    
    
    def output_ecounter_and_role(self, idx, encounter, role, held:Boolean=False):
        # Encounter classification
        encounter_mapping = {
            "None": 0,
            "OVERTAKING": 1,
            "HEAD_ON": 2,
            "CROSSING": 3
        }

        # Role classification
        role_mapping = {
            "None": 0,
            "GIVE_WAY": 1,
            "STAND_ON": 2
        }

        if held:
            setattr(self, f"held_encounter_status", encounter_mapping.get(encounter, 0))

            setattr(self, f"held_role_status", role_mapping.get(role, 0))
        
        else:
            setattr(self, f"encounter_wrt_tar_{idx}", encounter_mapping.get(encounter, 0))

            setattr(self, f"role_wrt_tar_{idx}", role_mapping.get(role, 0))
    
    
    def do_step(self, current_time: float, step_size: float) -> bool:
        try:
            # To take into account issue with all-zero initial value, 
            # Turn off the COLAV during the very first time step
            if current_time < step_size:
                self.colav_speed_reduction_factor      = 1.0 
                self.colav_heading_offset_deg       = 0.0
                self.colav_active                   = False
                self.ship_collision                 = False
                
                for i in range (1,4):
                    setattr(self, f"beta_own_to_tar_{i}", 0.0)
                    setattr(self, f"beta_tar_to_own_{i}", 0.0)
                    setattr(self, f"tcpa_own_to_tar_{i}", 0.0)
                    setattr(self, f"dcpa_own_to_tar_{i}", 0.0)
                    setattr(self, f"dist_own_to_tar_{i}", 0.0)
                    setattr(self, f"rr_own_to_tar_{i}", 0.0)
                
                return True
            
            ### INITIATE
            p_own                   = np.array([self.own_north, self.own_east], dtype=float)
            v_own                   = np.array([self.own_speed_north, self.own_speed_east])
            p_tar_list              = []
            v_tar_list              = []
            beta_own_to_tar_list    = []
            beta_tar_to_own_list    = []
            tcpa_list               = []
            dcpa_list               = []
            dist_list               = []
            range_rate_list         = []
            
            c = int(self.max_target_ship_count)
            c = max(0, min(c,3))
            
            for i in range (1, c+1):
                north       = getattr(self, f"tar_{i}_north")
                east        = getattr(self, f"tar_{i}_east")
                speed_north = getattr(self, f"tar_{i}_speed_north")
                speed_east  = getattr(self, f"tar_{i}_speed_east")

                p_tar = np.array([north, east], dtype=float)
                v_tar = np.array([speed_north, speed_east], dtype=float)
                
                p_tar_list.append(p_tar)
                v_tar_list.append(v_tar)
                
            ### Compute Relative Bearing (Beta), TCPA, and DCPA, Range Rate
            for i in range(c):
                # Relative distance
                r = p_tar_list[i] - p_own
                
                # RELATIVE VELOCITY
                v = v_tar_list[i] - v_own
                
                # Relative Bearing Own -> Tar
                theta_own_to_tar = np.arctan2(r[1], r[0])
                beta_own_to_tar  = self._wrap_to_pi(theta_own_to_tar - self.own_yaw_angle)
                setattr(self, f"beta_own_to_tar_{i+1}", beta_own_to_tar)
                beta_own_to_tar_list.append(beta_own_to_tar)
                
                # Relative Bearing Tar -> Own
                target_speed        = np.linalg.norm(v_tar_list[i])
                
                if target_speed > 1e-3:
                    # This assumes that target ship course == target ship heading
                    # Which may not be true at all time. But this is for simplification
                    target_course       = np.arctan2(v_tar_list[i][1], v_tar_list[i][0])
                    theta_tar_to_own    = np.arctan2(-r[1], -r[0])
                    beta_tar_to_own     = self._wrap_to_pi(theta_tar_to_own - target_course)
                    
                else:
                    beta_tar_to_own     = np.nan
                setattr(self, f"beta_tar_to_own_{i+1}", beta_tar_to_own)
                beta_tar_to_own_list.append(beta_tar_to_own)
                
                ## TCPA and DCPA
                v_norm_sq = np.dot(v, v)
                
                # If the squared norm of the speed is close to 0
                if v_norm_sq < 1e-6:
                    tcpa = np.nan               # Both ships are stationary to each other, signify as nan
                    dcpa = np.linalg.norm(r)
                else:
                    tcpa = - np.dot(r,v) / v_norm_sq
                    dcpa = np.linalg.norm(r + v * tcpa)
                    
                setattr(self, f"tcpa_own_to_tar_{i+1}", tcpa)
                setattr(self, f"dcpa_own_to_tar_{i+1}", dcpa)
                
                tcpa_list.append(tcpa)
                dcpa_list.append(dcpa)
                
                ## RANGE RATE
                dist = np.linalg.norm(r)
                dist_list.append(dist)
                setattr(self, f"dist_own_to_tar_{i+1}", dist)
                if dist < 1e-6:
                    range_rate = 0.0
                else:
                    r_hat = r / dist
                    range_rate = float(np.dot(r_hat, v))
                setattr(self, f"rr_own_to_tar_{i+1}", range_rate)
                range_rate_list.append(range_rate)
                
            ### COLAV DECISION
            # Set the collision status
            dist_arr            = np.array(dist_list, dtype=float)
            collision_status    = dist_arr <= self.collision_zone_radius
            self.ship_collision = bool(np.any(collision_status))    # OUTPUT
            
            if self.ship_collision:
                self.colav_speed_reduction_factor   = 0.0   # OUTPUT
                self.colav_heading_offset_deg       = 0.0   # OUTPUT
                
                return True
            
            # Score the threat level for each target ship
            candidates = []
            for i in range(c):
                tcpa = tcpa_list[i]
                dcpa = dcpa_list[i]
                rr   = range_rate_list[i]

                # A held target: whether it is past, and whether it is safe to return to the route,
                # is judged as if the own ship sailed along its route, so the avoidance turn itself
                # does not change it. The response follows the risk on the current heading.
                held = self.held_role_tar[i] != "None"
                if held:
                    tcpa_route, dcpa_route = self.cpa_on_route(p_tar_list[i] - p_own, v_tar_list[i])
                    # Past on the route -> release the target
                    if not tcpa_route > 0.0:
                        self.held_encounter_tar[i]  = "None"
                        self.held_role_tar[i]       = "None"
                        continue
                    # Safe to sail along the route -> no action for this target, but keep holding it
                    if dcpa_route > self.danger_zone_radius:
                        continue
                    # Opening on the current heading -> no risk, but keep avoiding
                    if not (tcpa > 0.0 and rr < 0.0):
                        candidates.append((0.0, i))
                        continue

                # Colav status
                # Active if there exists target with (in order):
                # dcpa < danger_zone_radius -> If it is going to violate the safety region
                # tcpa > 0                  -> If collision will happen in the future
                # tcpa < T_lookahead        -> If collision will happen soon
                # rr   < 0 (ideally)        -> Ideally is closing in
                # (a held target only needs to be closing in)

                if dcpa > self.danger_zone_radius and not held:
                    continue
                if tcpa is None or tcpa <= 0:
                    continue
                if tcpa > self.T_lookahead and not held:
                    continue
                if rr >= 0:
                    continue
                
                # Risk score
                tcpa_score = np.clip(1.0 - tcpa / self.T_lookahead, 0.0, 1.0)
                dcpa_score = np.clip(1.0 - dcpa / self.danger_zone_radius, 0.0, 1.0)
                rr_score = np.clip(-rr / self.own_ship_sog_max, 0.0, 1.0)

                # All coeffs must sum to 1
                tcpa_coeff  = 0.4
                dcpa_coeff  = 0.4
                rr_coeff    = 0.2
                score       = (tcpa_coeff * tcpa_score) + (dcpa_coeff * dcpa_score) + (rr_coeff * rr_score)
                candidates.append((score,i))
            
            # OUTPUTS
            self.colav_active   = bool(candidates)
            # Reset outputs for all targets
            for i in range(1, 4):
                setattr(self, f"risk_score_tar_{i}", 0.0)
                setattr(self, f"encounter_wrt_tar_{i}", 0)          # No encounter defined
                setattr(self, f"role_wrt_tar_{i}", 0)               # No role defined
            
            # Collected COLAV command
            hod_lists   = []
            srf_lists   = []
            enc_lists   = []
            rol_lists   = []
            
            # Then update scores encounter and role
            for score, i in candidates:
                ship_num = i + 1    # i is just list indexing. 
                setattr(self, f"risk_score_tar_{ship_num}", float(score))
                
                # Individual encounter classification
                encounter, role, heading_offset_deg, speed_reduction_factor = self.COLREG_situation_assessment(
                    beta_own_to_tar_list[i],
                    beta_tar_to_own_list[i],
                    range_rate_list[i],
                    float(score),
                    turning_direction=self.turning_direction,
                    held_encounter=self.held_encounter_tar[i],
                    held_role=self.held_role_tar[i]
                )

                # A held give-way target keeps at least the soft heading offset until it is safe to
                # return to the route, so a lower risk does not end the avoidance
                if self.held_role_tar[i] == "GIVE_WAY" and heading_offset_deg == 0.0:
                    direction           = self.PORT if self.turning_direction == "PORT" else self.STARBOARD
                    heading_offset_deg  = direction * self.soft_heading_offset_deg

                # Hold the encounter and role from the first avoidance action until the target is past
                if heading_offset_deg != 0.0:
                    self.held_encounter_tar[i]  = encounter
                    self.held_role_tar[i]       = role

                # Individual encounter and role outputs
                self.output_ecounter_and_role(
                    ship_num,
                    encounter,
                    role,
                    held=False
                )
                
                # Record the COLAV command
                srf_lists.append((speed_reduction_factor, i))
                hod_lists.append((heading_offset_deg, i))
                enc_lists.append((encounter, i))
                rol_lists.append((role, i))
            
            # Index Hold Logic
            def is_still_candidate(i):
                tcpa = tcpa_list[i]
                return (tcpa is not None) and (tcpa > 0.0) and (range_rate_list[i] < 0.0) and (dcpa_list[i] <= self.danger_zone_radius)

            # If the prioritized target is no longer a threat, (or the held target index is invalid) release the hold
            if self.prioritize_one_target:
                if (self.held_target_idx < 0) or (self.held_target_idx >= c) or (not is_still_candidate(self.held_target_idx)):
                    self.prioritize_one_target = False
                    self.timer = 0.0
            
            # Get the maximum score, then respons, else do nothing
            if candidates:
                # _, idx = max(candidates)
                best_score, idx  = max(candidates, key=lambda x: x[0]) # For every tuple in candidates, looks at element 0, i.e. the score
                
                # Evaluate encounter and role
                encounter               = next((enc for enc, i in enc_lists if i == idx), "None")
                role                    = next((rol for rol, i in rol_lists if i == idx), "None")
                
                ## Prioritize one_target if multiple ship in vicinity (and not yet prioritizing one target)
                # Start tracking the target
                if len(candidates) > 1 and (not self.prioritize_one_target):
                    self.held_target_idx = idx
                    self.prioritize_one_target = True   # PRIORITIZING ONLY HAPPEN WHEN WE HAVE >1 CANDIDATES
                    self.timer = 0.0
                    
                # If prioritize one target use held_target_idx, else use idx
                self.ship_priority_idx  = self.held_target_idx if self.prioritize_one_target else idx
                
                # Retrieve the COLAV command
                # srf_lists = (srf, i)
                # hod_lists = (hod, i)
                speed_reduction_factor  = next((srf for srf, i in srf_lists if i == idx), 1.0)
                heading_offset_deg      = next((hod for hod, i in hod_lists if i == idx), 0.0)

                # Give-way action from ACTION_LIST, when any target needs a give-way action
                give_way_needed = any(rol == "GIVE_WAY" and hod != 0.0
                                      for (rol, i), (hod, _) in zip(rol_lists, hod_lists))
                if self.action_list_enabled > 0.5 and give_way_needed:
                    targets                 = [i for _, i in candidates]
                    self.list_action_idx    = self.choose_list_action(targets, p_own, p_tar_list, v_tar_list)
                    offset, factor          = self.ACTION_LIST[self.list_action_idx]
                    direction               = self.PORT if self.turning_direction == "PORT" else self.STARBOARD
                    heading_offset_deg      = direction * offset
                    speed_reduction_factor  = factor
                else:
                    self.list_action_idx    = -1

                # OUTPUTS
                self.colav_speed_reduction_factor   = speed_reduction_factor
                self.colav_heading_offset_deg       = heading_offset_deg
                
                # Individual encounter and role outputs
                self.output_ecounter_and_role(
                    ship_num,
                    encounter,
                    role,
                    held=True
                )
                
                if self.prioritize_one_target:                        
                    self.timer += step_size
                    if self.timer >= self.hold_time:
                        self.prioritize_one_target = False
                        self.timer = 0.0
            
            else:
                # OUTPUTS
                self.colav_speed_reduction_factor   = 1.0
                self.colav_heading_offset_deg       = 0.0 # OUTPUT
                self.held_encounter_status          = 0
                self.held_role_status               = 0
                self.list_action_idx                = -1

                # No target ship is prioritized
                self.ship_priority_idx              = -1
            
        except Exception as e:
            # IMPORTANT: do not crash host
            print(f"[CollisionAvoidanceCOLREGS] ERROR t={current_time} dt={step_size}: {type(e).__name__}: {e}")
            print(traceback.format_exc())
            
            # Freeze dynamics (keep last state/outputs)
            self.colav_speed_reduction_factor   = 1.0     # clamp after scaling
            self.colav_heading_offset_deg       = 0.0 # OUTPUT
            self.colav_active                   = False
            self.ship_collision                 = False
            self.held_encounter_status          = 0
            self.held_role_status               = 0
            
        return True
            