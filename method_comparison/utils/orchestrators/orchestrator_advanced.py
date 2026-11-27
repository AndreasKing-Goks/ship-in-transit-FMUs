"""
The orchestrator of orchestrator/sit_cosim_fmpy.py, extended so that it can also run
the COLREGs-compliant collision avoidance (CollisionAvoidanceCOLREGS.fmu). It runs
both simulation configs of the method comparison.

Changes from the original, following orchestrator/complex_sit_cosim_fmpy.py on
the fm-ast branch:
- is_colregs_colav(): tells the two collision avoidance FMUs apart by the
  start value of the colav_tag parameter.
- AddAllShips(): the COLREGs collision avoidance gets the target ships'
  speed north and east instead of their heading and speed.
- get_masked_input_val_for_inactive_ship(): rules for the new inputs
  (own_speed_north/east, tar_*_speed_north/east, colav_heading_offset_deg,
  colav_speed_reduction_factor).
Everything else is inherited from the original.
"""

from pathlib import Path

from orchestrator import sit_cosim_fmpy
from orchestrator.utils import ShipDraw, compile_ship_params


class ShipInTransitCoSimulation(sit_cosim_fmpy.ShipInTransitCoSimulation):

    def is_colregs_colav(self, ship_id: str) -> bool:
        """
            True if the ship's COLAV block is the COLREGs-compliant collision
            avoidance, read from the start value of its colav_tag parameter.
        """
        slave = self.slaves.get(self.ship_slave(ship_id, "COLAV"))
        if slave is None:
            return False
        for variable in slave["model_description"].modelVariables:
            if variable.name == "colav_tag":
                return variable.start == "colregs-compliant_colav"
        return False


    def AddAllShips(self,
                    ship_configs: list,
                    ROOT: Path,):
        '''
            Add all ships based on its configuration and auto solve FMU
            connections between each ship entity. Also help adjusts for
            the Collision Avoidance FMU connection with the other relevant
            FMUs.

            This includes connections required for:
            -   **Collision Avoidance FMUs**
            -   inter-ship communication

            Same as the original, except for the target ship inputs of the
            COLREGs collision avoidance.
        '''

        # Store ship configs as the class attribute
        self.ship_configs = ship_configs

        for ship_config in ship_configs:
            prefix              = ship_config.get("id")
            SHIP_BLOCKS         = ship_config.get("SHIP_BLOCKS")
            SHIP_CONNECTIONS    = ship_config.get("SHIP_CONNECTIONS")
            SHIP_OBSERVERS      = ship_config.get("SHIP_OBSERVERS")
            fmu_params          = compile_ship_params(ship_config)
            enable_colav        = ship_config.get("enable_colav")

            # Spawn the ships
            spawn               = ship_config["spawn"]
            fmu_params          = self.spawn_ship(ship_id=prefix, spawn=spawn, fmu_params=fmu_params)

            # Add slaves
            for block, relpath in SHIP_BLOCKS:
                self.AddSlave(
                    name=self.ship_slave(prefix, block),
                    path=str(ROOT / relpath)
                )

            # Set initial values
            for block, p in fmu_params.items():
                self.SetInitialValues(slaveName=self.ship_slave(prefix, block), params=p)

            # Add internal connections
            for in_block, in_var, out_block, out_var in SHIP_CONNECTIONS:
                self.AddSlaveConnection(
                    slaveInputName=self.ship_slave(prefix, in_block),
                    slaveInputVar=in_var,
                    slaveOutputName=self.ship_slave(prefix, out_block),
                    slaveOutputVar=out_var,
                )

            # Add COLAV FMU for the ship that has it
            if enable_colav:
                # All other ships (exclude self)
                targets = [sc for sc in ship_configs if sc.get("id") != prefix]

                for idx, tgt in enumerate(targets, start=1):
                    tgt_prefix = tgt.get("id")

                    self.AddSlaveConnection(
                        slaveInputName=self.ship_slave(prefix, "COLAV"),
                        slaveInputVar=f"tar_{idx}_north",
                        slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                        slaveOutputVar="north",
                    )
                    self.AddSlaveConnection(
                        slaveInputName=self.ship_slave(prefix, "COLAV"),
                        slaveInputVar=f"tar_{idx}_east",
                        slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                        slaveOutputVar="east",
                    )
                    if self.is_colregs_colav(prefix):
                        # COLREGs collision avoidance: target speed north and east
                        self.AddSlaveConnection(
                            slaveInputName=self.ship_slave(prefix, "COLAV"),
                            slaveInputVar=f"tar_{idx}_speed_north",
                            slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                            slaveOutputVar="d_north",
                        )
                        self.AddSlaveConnection(
                            slaveInputName=self.ship_slave(prefix, "COLAV"),
                            slaveInputVar=f"tar_{idx}_speed_east",
                            slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                            slaveOutputVar="d_east",
                        )
                    else:
                        # Simple collision avoidance: target heading and speed
                        self.AddSlaveConnection(
                            slaveInputName=self.ship_slave(prefix, "COLAV"),
                            slaveInputVar=f"tar_{idx}_yaw_angle",
                            slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                            slaveOutputVar="yaw_angle_rad",
                        )
                        self.AddSlaveConnection(
                            slaveInputName=self.ship_slave(prefix, "COLAV"),
                            slaveInputVar=f"tar_{idx}_measured_speed",
                            slaveOutputName=self.ship_slave(tgt_prefix, "SHIP_MODEL"),
                            slaveOutputVar="total_ship_speed",
                        )

            # Add observers (namespaced keys)
            for block, var, label in SHIP_OBSERVERS:
                self.AddObserverTimeSeriesWithLabel(
                    name=f"{prefix}.{var}",
                    slaveName=self.ship_slave(prefix, block),
                    variable=var,
                    var_label=label
                )

            # Add ShipDraw class
            draw_attr = f"{prefix}_draw"
            setattr(self,
                    draw_attr,
                    ShipDraw(fmu_params["SHIP_MODEL"].get("length_of_ship"), fmu_params["SHIP_MODEL"].get("width_of_ship")))


    def get_masked_input_val_for_inactive_ship(self, ship_id, in_slave, in_var):
        """
            Masking rules for the inputs that only the COLREGs collision avoidance
            setup has. All other inputs follow the rules of the original.
        """
        in_slave_base_name = self.get_fmu_base_name(in_slave)
        key = (in_slave_base_name, in_var)

        # Own speed north and east: passed through from the ship model
        passthrough_from_ship_model = {
            ("COLAV", "own_speed_north"): "d_north",
            ("COLAV", "own_speed_east"): "d_east",
        }
        if key in passthrough_from_ship_model:
            return self.GetLastValue(
                slaveName=self.ship_slave(ship_id, "SHIP_MODEL"),
                slaveVar=passthrough_from_ship_model[key]
            )

        # Collision avoidance outputs, as inputs to the controllers: held at zero
        zero_mask = {
            ("AUTOPILOT", "colav_heading_offset_deg"),
            ("SHAFT_SPEED_CONTROLLER", "colav_speed_reduction_factor"),
            ("SPEED_CONTROLLER", "colav_speed_reduction_factor"),
        }
        if key in zero_mask:
            return 0.0

        # Target speed north and east: held at zero. Checked here, before the
        # original's rules, because the original sets every COLAV input named
        # tar_*_north or tar_*_east to a far away position.
        if in_slave_base_name == "COLAV" and in_var.startswith("tar_") \
                and in_var.endswith(("_speed_north", "_speed_east")):
            return 0.0

        return super().get_masked_input_val_for_inactive_ship(ship_id, in_slave, in_var)
