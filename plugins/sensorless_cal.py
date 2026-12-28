# Sensorless homing calibration plugin for CoreXY TMC2209 printers (Kalico)
#
# Registers CALIBRATE_SENSORLESS with two modes:
#   MODE=PROFILE (default): free-travel StallGuard SG_RESULT sweep across speeds
#   MODE=HOME: repeatable endstop homing sweep across SGTHRS candidates
#
# Designed for Bondtech INDX front-dock clearances on Sovol SV08 (Y safe >= 55).
# Place in ~/klipper/klippy/plugins/ and add [sensorless_cal] to printer.cfg.

import logging
import statistics

from klippy.extras.homing import Homing


def _clamp(val, lo, hi):
    return max(lo, min(hi, val))


def _parse_floats(text, default):
    if text is None or not text.strip():
        return list(default)
    return [float(part.strip()) for part in text.split(",") if part.strip()]


def _parse_ints(text, default):
    if text is None or not text.strip():
        return list(default)
    return [int(float(part.strip())) for part in text.split(",") if part.strip()]


class SensorlessCal:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.safe_x_center = config.getfloat("safe_x_center", 177.5)
        self.safe_y_center = config.getfloat("safe_y_center", 168.0)
        self.x_sweep_min = config.getfloat("x_sweep_min", 60.0)
        self.x_sweep_max = config.getfloat("x_sweep_max", 295.0)
        self.y_sweep_min = config.getfloat("y_sweep_min", 55.0)
        self.y_sweep_max = config.getfloat("y_sweep_max", 285.0)

        self.toolhead = None
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.gcode.register_command(
            "CALIBRATE_SENSORLESS",
            self.cmd_CALIBRATE_SENSORLESS,
            desc="Calibrate TMC2209 sensorless homing speed and SGTHRS for X/Y",
        )

    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")

    def _get_tmc(self, stepper_name):
        obj = self.printer.lookup_object("tmc2209 " + stepper_name, None)
        if obj is None:
            raise self.printer.command_error(
                "CALIBRATE_SENSORLESS: [tmc2209 %s] not found" % stepper_name
            )
        return obj

    def _read_field_live(self, tmc, field_name):
        reg_name = tmc.fields.lookup_register(field_name)
        val = tmc.mcu_tmc.get_register(reg_name)
        return tmc.fields.get_field(field_name, val, reg_name)

    def _write_field(self, tmc, field_name, value):
        reg_name = tmc.fields.lookup_register(field_name)
        new_reg = tmc.fields.set_field(field_name, value)
        tmc.mcu_tmc.set_register(reg_name, new_reg)

    def _check_ready(self, gcmd):
        pstats = self.printer.lookup_object("print_stats", None)
        if pstats is not None:
            state = pstats.get_status(self.printer.get_reactor().monotonic()).get("state")
            if state in ("printing", "paused"):
                raise gcmd.error(
                    "CALIBRATE_SENSORLESS: refused while print_stats state is '%s'" % state
                )
        kin = self.toolhead.get_kinematics()
        homed = kin.get_status(self.printer.get_reactor().monotonic()).get("homed_axes", "")
        if "x" not in homed or "y" not in homed:
            raise gcmd.error("CALIBRATE_SENSORLESS: home X and Y first (G28 X Y)")

    def _get_limits(self):
        st = self.toolhead.get_status(self.printer.get_reactor().monotonic())
        return st.get("max_accel", 3000.0), st.get("square_corner_velocity", 5.0)

    def _set_accel(self, accel):
        self.gcode.run_script_from_command("SET_VELOCITY_LIMIT ACCEL=%.1f" % accel)

    def _get_currents(self, stepper_name, tmc):
        now = self.printer.get_reactor().monotonic()
        st = tmc.get_status(now)
        run_cur = st.get("run_current")
        hold_cur = st.get("hold_current")
        cfg_sec = (
            self.printer.lookup_object("configfile")
            .get_status(now)
            .get("settings", {})
            .get("tmc2209 " + stepper_name, {})
        )
        home_cur = cfg_sec.get("home_current", run_cur)
        return run_cur, hold_cur, home_cur

    def _set_current(self, stepper_name, run_cur=None, hold_cur=None, home_cur=None):
        parts = ["SET_TMC_CURRENT STEPPER=%s" % stepper_name]
        if run_cur is not None:
            parts.append("CURRENT=%.3f" % run_cur)
        if hold_cur is not None and hold_cur > 0:
            parts.append("HOLDCURRENT=%.3f" % hold_cur)
        if home_cur is not None:
            parts.append("HOMECURRENT=%.3f" % home_cur)
        self.gcode.run_script_from_command(" ".join(parts))

    def _get_counts(self):
        kin = self.toolhead.get_kinematics()
        sa = kin.rails[0].get_steppers()[0]
        sb = kin.rails[1].get_steppers()[0]
        return sa.get_mcu_position(), sb.get_mcu_position(), sa.get_step_dist(), sb.get_step_dist()

    def _sample_move(self, target_xy, speed, tmc_x, tmc_y, interval):
        reactor = self.printer.get_reactor()
        cur = self.toolhead.get_position()
        dx = target_xy[0] - cur[0]
        dy = target_xy[1] - cur[1]
        dist = (dx * dx + dy * dy) ** 0.5
        self.toolhead.wait_moves()
        t_start = reactor.monotonic()
        self.toolhead.manual_move([target_xy[0], target_xy[1], cur[2]], speed)
        move_time = dist / float(speed)
        t_end_est = self.toolhead.get_last_move_time()
        mcu = self.printer.lookup_object("mcu")
        skip_s = move_time * 0.15
        keep_until = move_time * 0.85

        samples_x = []
        samples_y = []
        while True:
            now = reactor.monotonic()
            elapsed = now - t_start
            pt = mcu.estimated_print_time(now)
            if skip_s <= elapsed <= keep_until:
                samples_x.append(self._read_field_live(tmc_x, "sg_result"))
                samples_y.append(self._read_field_live(tmc_y, "sg_result"))
            if pt > t_end_est + 0.02 and elapsed >= move_time:
                break
            reactor.pause(now + interval)
        self.toolhead.wait_moves()
        return samples_x, samples_y

    def _run_profile(self, gcmd):
        axis_arg = gcmd.get("AXIS", "BOTH").upper()
        if axis_arg not in ("X", "Y", "BOTH"):
            raise gcmd.error("CALIBRATE_SENSORLESS: AXIS must be X, Y, or BOTH")
        speeds = [
            _clamp(s, 10.0, 100.0)
            for s in _parse_floats(gcmd.get("SPEEDS", "20,30,40,50"), [20, 30, 40, 50])
        ]
        current = _clamp(gcmd.get_float("CURRENT", 0.7), 0.3, 1.2)
        accel = _clamp(gcmd.get_float("ACCEL", 3000.0), 500.0, 10000.0)
        interval = _clamp(gcmd.get_float("INTERVAL", 0.025), 0.01, 0.2)

        tmc_x = self._get_tmc("stepper_x")
        tmc_y = self._get_tmc("stepper_y")
        rx, hx, _ = self._get_currents("stepper_x", tmc_x)
        ry, hy, _ = self._get_currents("stepper_y", tmc_y)

        orig_accel, _ = self._get_limits()
        orig_cur = {
            "stepper_x": (rx, hx),
            "stepper_y": (ry, hy),
        }
        orig_fields = {
            "stepper_x": {
                f: tmc_x.fields.get_field(f)
                for f in ("en_spreadcycle", "tpwmthrs", "tcoolthrs")
            },
            "stepper_y": {
                f: tmc_y.fields.get_field(f)
                for f in ("en_spreadcycle", "tpwmthrs", "tcoolthrs")
            },
        }

        axes = ("X", "Y") if axis_arg == "BOTH" else (axis_arg,)
        gcmd.respond_info(
            "CALIBRATE_SENSORLESS MODE=PROFILE: axes=%s speeds=%s current=%.2fA accel=%.0f"
            % (axis_arg, ",".join("%.0f" % s for s in speeds), current, accel)
        )

        try:
            self._set_accel(accel)
            for name, tmc in (("stepper_x", tmc_x), ("stepper_y", tmc_y)):
                self._write_field(tmc, "en_spreadcycle", 0)
                self._write_field(tmc, "tpwmthrs", 0)
                self._write_field(tmc, "tcoolthrs", 0xFFFFF)
                self._set_current(name, run_cur=current, hold_cur=current)

            for ax in axes:
                best = None
                cur_z = self.toolhead.get_position()[2]
                gcmd.respond_info("--- Profile Axis %s ---" % ax)
                if ax == "X":
                    self.toolhead.manual_move([self.x_sweep_min, self.safe_y_center, cur_z], 80.0)
                    p_a = (self.x_sweep_max, self.safe_y_center)
                    p_b = (self.x_sweep_min, self.safe_y_center)
                else:
                    self.toolhead.manual_move([self.safe_x_center, self.y_sweep_min, cur_z], 80.0)
                    p_a = (self.safe_x_center, self.y_sweep_max)
                    p_b = (self.safe_x_center, self.y_sweep_min)
                self.toolhead.wait_moves()

                for spd in speeds:
                    sx_fwd, sy_fwd = self._sample_move(p_a, spd, tmc_x, tmc_y, interval)
                    sx_rev, sy_rev = self._sample_move(p_b, spd, tmc_x, tmc_y, interval)
                    sx = sx_fwd + sx_rev
                    sy = sy_fwd + sy_rev
                    if not sx or not sy:
                        gcmd.respond_info("  speed=%4.0f mm/s: insufficient samples" % spd)
                        continue
                    min_x, med_x, max_x = min(sx), statistics.median(sx), max(sx)
                    min_y, med_y, max_y = min(sy), statistics.median(sy), max(sy)
                    min_both = min(min_x, min_y)
                    rec_sg = int(min_both * 0.42)
                    spread = max(max_x - min_x, max_y - min_y)
                    gcmd.respond_info(
                        "  speed=%4.0f mm/s | X sg=%3d/%.0f/%3d | Y sg=%3d/%.0f/%3d | rec SGTHRS<=%d"
                        % (spd, min_x, med_x, max_x, min_y, med_y, max_y, rec_sg)
                    )
                    score = (min_both, -spread)
                    if best is None or score > best[0]:
                        best = (score, spd, min_both, rec_sg)

                if best is not None:
                    _, b_spd, b_min, b_rec = best
                    gcmd.respond_info(
                        "  => Cleanest %s speed: %.0f mm/s (min SG_RESULT=%d, start SGTHRS=%d)"
                        % (ax, b_spd, b_min, b_rec)
                    )
        finally:
            self.toolhead.wait_moves()
            for name, tmc in (("stepper_x", tmc_x), ("stepper_y", tmc_y)):
                try:
                    for f, v in orig_fields[name].items():
                        self._write_field(tmc, f, v)
                    rc, hc = orig_cur[name]
                    self._set_current(name, run_cur=rc, hold_cur=hc)
                except Exception:
                    logging.exception("sensorless_cal: failed restoring %s" % name)
            try:
                self._set_accel(orig_accel)
            except Exception:
                logging.exception("sensorless_cal: failed restoring accel")

    def _run_home_sweep(self, gcmd):
        axis_arg = gcmd.get("AXIS", "X").upper()
        if axis_arg not in ("X", "Y"):
            raise gcmd.error("CALIBRATE_SENSORLESS MODE=HOME: AXIS must be X or Y")
        speed = _clamp(gcmd.get_float("SPEED", 40.0), 10.0, 100.0)
        current = _clamp(gcmd.get_float("CURRENT", 0.7), 0.3, 1.2)
        sg_list = [
            _clamp(v, 0, 255)
            for v in _parse_ints(
                gcmd.get("SGTHRS", "75,70,65,60,55,50"), [75, 70, 65, 60, 55, 50]
            )
        ]
        repeats = _clamp(gcmd.get_int("REPEATS", 3), 1, 10)
        dist = _clamp(gcmd.get_float("DIST", 60.0), 20.0, 150.0)
        accel = _clamp(gcmd.get_float("ACCEL", 3000.0), 500.0, 10000.0)
        sync = gcmd.get_int("SYNC", 1, minval=0, maxval=1)

        axis_idx = 0 if axis_arg == "X" else 1
        kin = self.toolhead.get_kinematics()
        rail = kin.rails[axis_idx]
        tmc_x = self._get_tmc("stepper_x")
        tmc_y = self._get_tmc("stepper_y")
        _, _, hcx = self._get_currents("stepper_x", tmc_x)
        _, _, hcy = self._get_currents("stepper_y", tmc_y)
        dual_stall = self.printer.lookup_object("xy_dual_stall", None)

        orig_accel, _ = self._get_limits()
        orig_homing_speed = rail.homing_speed
        orig_sg = {
            "stepper_x": tmc_x.fields.get_field("sgthrs"),
            "stepper_y": tmc_y.fields.get_field("sgthrs"),
        }
        orig_home_cur = {
            "stepper_x": hcx,
            "stepper_y": hcy,
        }

        endstop_pos = rail.position_endstop
        pos_min, pos_max = rail.get_range()
        homing_dir = 1.0 if rail.homing_positive_dir else -1.0
        safe_backoff = endstop_pos - homing_dir * dist
        safe_backoff = _clamp(safe_backoff, pos_min + 5.0, pos_max - 5.0)
        expected_dist = abs(endstop_pos - safe_backoff)

        gcmd.respond_info(
            "CALIBRATE_SENSORLESS MODE=HOME: axis=%s speed=%.0f current=%.2fA dist=%.1f "
            "repeats=%d sync=%d sgthrs=%s"
            % (
                axis_arg,
                speed,
                current,
                expected_dist,
                repeats,
                sync,
                ",".join(str(v) for v in sg_list),
            )
        )

        passing = []
        try:
            self._set_accel(accel)
            rail.homing_speed = speed
            self._set_current("stepper_x", home_cur=current)
            self._set_current("stepper_y", home_cur=current)

            # Move orthogonal axis to safe center (clear of front docks)
            cur = self.toolhead.get_position()
            if axis_idx == 0:
                self.toolhead.manual_move([cur[0], self.safe_y_center, cur[2]], 80.0)
            else:
                self.toolhead.manual_move([self.safe_x_center, cur[1], cur[2]], 80.0)
            self.toolhead.wait_moves()

            for sg in sg_list:
                if sync:
                    self._write_field(tmc_x, "sgthrs", sg)
                    self._write_field(tmc_y, "sgthrs", sg)
                else:
                    self._write_field(tmc_x if axis_idx == 0 else tmc_y, "sgthrs", sg)

                ok_travels = []
                early = False
                max_rounds = repeats
                r = 0
                while r < max_rounds:
                    r += 1
                    cur = self.toolhead.get_position()
                    tgt = list(cur[:3])
                    tgt[axis_idx] = safe_backoff
                    self.toolhead.manual_move(tgt, 60.0)
                    self.toolhead.wait_moves()

                    sa0, sb0, sda, sdb = self._get_counts()

                    homing_state = Homing(self.printer, gcmd)
                    homing_state.set_axes([axis_idx])
                    kin.home(homing_state)
                    self.toolhead.wait_moves()

                    sa1, sb1, _, _ = self._get_counts()
                    da = (sa1 - sa0) * sda
                    db = (sb1 - sb0) * sdb
                    if axis_idx == 0:
                        travel = abs((da + db) * 0.5)
                    else:
                        travel = abs((da - db) * 0.5)

                    who = "-"
                    if dual_stall is not None and dual_stall.history:
                        who = str(dual_stall.history[-1][1])

                    if travel < expected_dist - 1.5:
                        gcmd.respond_info(
                            "  SGTHRS=%3d round %d: EARLY_STALL travel=%.2fmm (short by %.2fmm, trig=%s)"
                            % (sg, r, travel, expected_dist - travel, who)
                        )
                        early = True
                        break
                    elif r == 1 and travel > expected_dist + 1.5 and max_rounds == repeats:
                        max_rounds += 1
                        gcmd.respond_info(
                            "  SGTHRS=%3d round %d: RECOVERY travel=%.2fmm (trig=%s), adding extra round"
                            % (sg, r, travel, who)
                        )
                    else:
                        ok_travels.append(travel)
                        gcmd.respond_info(
                            "  SGTHRS=%3d round %d: OK travel=%.2fmm (trig=%s)"
                            % (sg, r, travel, who)
                        )

                if not early and len(ok_travels) >= repeats:
                    spread = max(ok_travels) - min(ok_travels)
                    gcmd.respond_info(
                        "  => SGTHRS=%3d PASS (%d/%d ok, spread=%.3fmm)"
                        % (sg, len(ok_travels), repeats, spread)
                    )
                    passing.append((sg, spread))
                else:
                    gcmd.respond_info("  => SGTHRS=%3d FAIL" % sg)

            if passing:
                rec_sg, rec_spread = max(passing, key=lambda item: item[0])
                summary = ", ".join("%d(%.3fmm)" % (s, sp) for s, sp in passing)
                gcmd.respond_info(
                    "Summary %s: PASS=[%s] -> Recommended highest passing SGTHRS=%d (spread=%.3fmm)"
                    % (axis_arg, summary, rec_sg, rec_spread)
                )
            else:
                gcmd.respond_info(
                    "Summary %s: No SGTHRS passed all repeats. Try lower values or a different SPEED/CURRENT."
                    % axis_arg
                )
        finally:
            self.toolhead.wait_moves()
            rail.homing_speed = orig_homing_speed
            try:
                self._write_field(tmc_x, "sgthrs", orig_sg["stepper_x"])
                self._write_field(tmc_y, "sgthrs", orig_sg["stepper_y"])
            except Exception:
                logging.exception("sensorless_cal: failed restoring sgthrs")
            try:
                self._set_current("stepper_x", home_cur=orig_home_cur["stepper_x"])
                self._set_current("stepper_y", home_cur=orig_home_cur["stepper_y"])
            except Exception:
                logging.exception("sensorless_cal: failed restoring home_current")
            try:
                self._set_accel(orig_accel)
            except Exception:
                logging.exception("sensorless_cal: failed restoring accel")

    def cmd_CALIBRATE_SENSORLESS(self, gcmd):
        self._check_ready(gcmd)
        mode = gcmd.get("MODE", "PROFILE").upper()
        if mode == "PROFILE":
            self._run_profile(gcmd)
        elif mode == "HOME":
            self._run_home_sweep(gcmd)
        else:
            raise gcmd.error("CALIBRATE_SENSORLESS: MODE must be PROFILE or HOME")


def load_config(config):
    return SensorlessCal(config)
