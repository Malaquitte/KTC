# KTC Axiscope — calibrage des offsets d'outils pour KTC (Klipper ToolChanger, fork Malaquitte)
#
#   * X / Y : par caméra (principe d'Axiscope, https://github.com/nic335/Axiscope) — on centre T0
#             sur le réticule et on enregistre cette position de référence, puis on centre chaque
#             outil Tn au même endroit : offset XY = position machine(Tn) - position machine(T0).
#   * Z     : par le sexball, en réutilisant la sonde de [tools_calibrate] (même broche, pas de
#             double déclaration) : offset Z = déclenchement(Tn) - déclenchement(T0).
#
# Les offsets sont écrits avec KTC_TOOL_OFFSET_SAVE (persistés par KTC dans ktc_variables.cfg).
# Les positions de référence (caméra, sexball) sont persistées via [save_variables].
#
# Toutes les positions manipulées ici sont des positions MACHINE (toolhead), donc indépendantes
# des SET_GCODE_OFFSET appliqués par KTC au changement d'outil.
#
# Copyright (C) 2026  Thomas Zeimet — basé sur Axiscope (MIT, Nic335 & N3MI-DG)
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging

VAR_CAM = "axiscope_cam_ref"
VAR_BALL = "axiscope_ball"
VAR_BALL_VEC = "axiscope_ball_vec"


class KtcAxiscope:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        gcode_macro = self.printer.load_object(config, 'gcode_macro')

        # Position approximative de la caméra (machine) quand T0 est au centre du réticule.
        # Affinée par AXISCOPE_SET_REFERENCE puis persistée.
        self.camera_x = config.getfloat('camera_x', None)
        self.camera_y = config.getfloat('camera_y', None)
        self.camera_z = config.getfloat('camera_z', None)
        # Position approximative du sommet de la bille (machine, avec T0). Affinée par
        # AXISCOPE_LOCATE_BALL puis persistée.
        self.ball_x = config.getfloat('ball_x', None)
        self.ball_y = config.getfloat('ball_y', None)
        self.ball_z = config.getfloat('ball_z', None)
        # Vecteur fixe caméra -> bille (même module) : position bille = référence caméra + vecteur.
        # Permet d'aller à la bille dès que la référence XY caméra est faite, sans coordonnées absolues.
        self.ball_vec_x = config.getfloat('ball_from_camera_x', None)
        self.ball_vec_y = config.getfloat('ball_from_camera_y', None)
        self.ball_approach_z = config.getfloat('ball_approach_z', 60.)

        self.reference_tool = config.getint('reference_tool', 0)
        # Z machine MINIMAL pour tout trajet XY et tout changement d'outil vers / depuis la caméra
        # et la bille (évite toute collision avec le module sexball + caméra).
        self.safe_z = config.getfloat('safe_z', 60.)
        self.travel_speed = config.getfloat('travel_speed', 150., above=0.)
        self.z_speed = config.getfloat('z_speed', 15., above=0.)
        self.probe_start_lift = config.getfloat('probe_start_lift', 3., above=0.)
        self.probe_max_distance = config.getfloat('probe_max_distance', 10., above=0.)
        self.probe_samples = config.getint('probe_samples', 0, minval=0)  # 0 = valeur de [tools_calibrate]
        self.max_xy_offset = config.getfloat('max_xy_offset', 5., above=0.)
        self.max_z_offset = config.getfloat('max_z_offset', 3., above=0.)

        # Hooks G-code (Jinja), comme Axiscope : start / avant-après prise d'outil / fin.
        self.start_gcode = gcode_macro.load_template(config, 'start_gcode', '')
        self.before_pickup_gcode = gcode_macro.load_template(config, 'before_pickup_gcode', '')
        self.after_pickup_gcode = gcode_macro.load_template(config, 'after_pickup_gcode', '')
        self.before_probe_gcode = gcode_macro.load_template(config, 'before_probe_gcode', '')
        self.after_probe_gcode = gcode_macro.load_template(config, 'after_probe_gcode', '')
        self.finish_gcode = gcode_macro.load_template(config, 'finish_gcode', '')

        self.cam_ref = None          # [x, y, z] machine, T0 centré sur le réticule
        self.ball_ref = None         # [x, y, z] machine, centre / déclenchement de la bille avec T0
        self.ball_vec = None         # [dx, dy] caméra -> bille
        self.xy_results = {}         # {"1": [x, y]} offsets XY calculés, pas encore enregistrés
        self.z_results = {}          # {"1": {"trigger": z, "offset": dz}}
        self.ktc = None
        self.tools_calibrate = None
        # « Session » de référencement : chaque G28 peut décaler la tête de ~0,3 mm (répétabilité
        # des fins de course). Les références T0 (caméra XY, déclenchement Z) ne valent donc que
        # pour le référencement pendant lequel elles ont été prises.
        self.home_gen = 0
        self.cam_gen = -1            # home_gen au moment de AXISCOPE_SET_REFERENCE
        self.zref_gen = -1           # home_gen au moment de la mesure Z de T0

        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("homing:home_rails_end", self._handle_home)

        for name in ('AXISCOPE_GOTO_CAMERA', 'AXISCOPE_SET_REFERENCE',
                     'AXISCOPE_CAPTURE', 'AXISCOPE_SAVE_XY', 'AXISCOPE_CLEAR',
                     'AXISCOPE_GOTO_BALL', 'AXISCOPE_GOTO_BALL_FROM_CAMERA', 'AXISCOPE_LOCATE_BALL', 'AXISCOPE_SET_BALL',
                     'AXISCOPE_PROBE_Z', 'AXISCOPE_SAVE_Z', 'AXISCOPE_CALIBRATE_Z',
                     'AXISCOPE_STATUS'):
            func = getattr(self, 'cmd_' + name)
            self.gcode.register_command(name, func,
                                        desc=getattr(self, 'cmd_%s_help' % name))

    # ------------------------------------------------------------------ helpers
    def _handle_ready(self):
        self.ktc = self.printer.lookup_object('ktc', None)
        self.tools_calibrate = self.printer.lookup_object('tools_calibrate', None)
        sv = self.printer.lookup_object('save_variables', None)
        variables = getattr(sv, 'allVariables', {}) if sv else {}
        cam = variables.get(VAR_CAM)
        ball = variables.get(VAR_BALL)
        if cam:
            self.cam_ref = [float(v) for v in cam]
        elif None not in (self.camera_x, self.camera_y, self.camera_z):
            self.cam_ref = [self.camera_x, self.camera_y, self.camera_z]
        vec = variables.get(VAR_BALL_VEC)
        if vec:
            self.ball_vec = [float(v) for v in vec]
        elif None not in (self.ball_vec_x, self.ball_vec_y):
            self.ball_vec = [self.ball_vec_x, self.ball_vec_y]
        if ball:
            self.ball_ref = [float(v) for v in ball]
        elif None not in (self.ball_x, self.ball_y, self.ball_z):
            self.ball_ref = [self.ball_x, self.ball_y, self.ball_z]

    def _handle_home(self, homing_state, rails):
        self.home_gen += 1

    def _cam_session_ok(self):
        return self.cam_ref is not None and self.cam_gen == self.home_gen

    def _zref_session_ok(self):
        return str(self.reference_tool) in self.z_results and self.zref_gen == self.home_gen

    def _toolhead(self):
        return self.printer.lookup_object('toolhead')

    def _require_homed(self, gcmd):
        th = self._toolhead()
        homed = th.get_status(self.reactor.monotonic())['homed_axes']
        if not all(a in homed for a in 'xyz'):
            raise gcmd.error("AXISCOPE : faire un G28 d'abord.")

    def _disabled_motion_steppers(self):
        se = self.printer.lookup_object('stepper_enable', None)
        if se is None:
            return []
        steppers = se.get_status(self.reactor.monotonic()).get('steppers', {})
        return sorted(n for n, on in steppers.items()
                      if n.startswith('stepper_') and not on)

    def _ensure_homed(self, gcmd):
        """Autorise un déplacement vers la caméra / la bille.
        - Un moteur X/Y/Z désengagé : position de la tête inconnue -> REFUS, aucun G28 automatique
          (risque de collision avec le sexball ou la caméra) ; c'est à l'utilisateur de décider.
        - Moteurs engagés mais axes non référencés : G28 (homing au centre via safe_z_home)."""
        off = self._disabled_motion_steppers()
        if off:
            raise gcmd.error(
                "AXISCOPE : moteurs non engagés (%s). Position de la tête inconnue : aucun "
                "déplacement ni homing automatique, pour éviter une collision avec le sexball ou "
                "la caméra. Vérifiez la position de la tête et lancez G28 vous-même, puis "
                "relancez la commande." % ", ".join(off))
        th = self._toolhead()
        homed = th.get_status(self.reactor.monotonic())['homed_axes']
        if not all(a in homed for a in 'xyz'):
            gcmd.respond_info("AXISCOPE : axes non référencés (%s) -> G28." % (homed or "aucun"))
            self.gcode.run_script_from_command("G28")
            th.wait_moves()
            homed = th.get_status(self.reactor.monotonic())['homed_axes']
            if not all(a in homed for a in 'xyz'):
                raise gcmd.error("AXISCOPE : G28 n'a pas référencé XYZ.")

    def _lift_safe(self):
        """Monte (verticalement) à safe_z si la tête est plus bas."""
        th = self._toolhead()
        th.wait_moves()
        if th.get_position()[2] < self.safe_z:
            th.manual_move([None, None, self.safe_z], self.z_speed)
            th.wait_moves()

    def _active_tool_number(self):
        if self.ktc is None:
            return None
        tool = self.ktc.active_tool
        n = getattr(tool, 'number', None)
        if n is None or n < 0:
            return None
        return n

    def _tool(self, n, gcmd):
        tool = self.ktc.all_tools_by_number.get(n) if self.ktc else None
        if tool is None:
            raise gcmd.error("AXISCOPE : outil T%s introuvable dans KTC." % n)
        return tool

    def _tool_numbers(self):
        if self.ktc is None:
            return []
        return sorted(n for n in self.ktc.all_tools_by_number.keys()
                      if n is not None and n >= 0)

    def _raw_offset(self, n, gcmd):
        # Offset propre à l'outil (sans le global_offset KTC), tel qu'enregistré.
        return list(self._tool(n, gcmd).offset)

    def _run_template(self, template, extra=None):
        if template is None:
            return
        ctx = template.create_template_context()
        ctx['axiscope'] = self.get_status(self.reactor.monotonic())
        if extra:
            ctx.update(extra)
        template.run_gcode_from_command(ctx)

    def _select_tool(self, n, gcmd):
        if self._active_tool_number() == n:
            return
        self._lift_safe()          # jamais de changement d'outil sous safe_z
        self._run_template(self.before_pickup_gcode, {'tool': n})
        self.gcode.run_script_from_command("T%d" % n)
        self._toolhead().wait_moves()
        if self._active_tool_number() != n:
            raise gcmd.error("AXISCOPE : T%d n'a pas été pris (outil actif : %s)."
                             % (n, self._active_tool_number()))
        self._run_template(self.after_pickup_gcode, {'tool': n})

    def _move_machine(self, x, y, z):
        """Monte à max(safe_z, z) AVANT tout trajet XY, va en XY, puis descend à z (coordonnées machine)."""
        th = self._toolhead()
        pos = th.get_position()
        lift = max(pos[2], self.safe_z, z)
        if pos[2] < lift:
            th.manual_move([None, None, lift], self.z_speed)
        th.manual_move([x, y, None], self.travel_speed)
        if z != lift:
            th.manual_move([None, None, z], self.z_speed)
        th.wait_moves()

    def _save_var(self, name, values):
        if self.printer.lookup_object('save_variables', None) is None:
            self.gcode.respond_info("AXISCOPE : pas de [save_variables], %s non persisté." % name)
            return
        val = "[%s]" % ",".join("%.4f" % v for v in values)
        self.gcode.run_script_from_command(
            "SAVE_VARIABLE VARIABLE=%s VALUE=\"%s\"" % (name, val))

    def _offset_target(self, n, base, gcmd):
        # Position machine pour que l'outil n soit au même point que la référence (T0),
        # en tenant compte des offsets XY déjà connus de l'outil.
        ref_off = self._raw_offset(self.reference_tool, gcmd)
        off = self._raw_offset(n, gcmd)
        return [base[0] + off[0] - ref_off[0], base[1] + off[1] - ref_off[1]]

    # ---------------------------------------------------------------- caméra XY
    cmd_AXISCOPE_GOTO_CAMERA_help = ("Prend l'outil (TOOL=n, défaut : actif) et le place au-dessus "
                                     "de la caméra, en tenant compte de son offset XY actuel.")

    def cmd_AXISCOPE_GOTO_CAMERA(self, gcmd):
        self._ensure_homed(gcmd)
        n = gcmd.get_int('TOOL', self._active_tool_number())
        if n is None:
            raise gcmd.error("AXISCOPE : aucun outil actif, préciser TOOL=n.")
        if self.cam_ref is None:
            raise gcmd.error("AXISCOPE : position caméra inconnue. Renseigner camera_x/y/z dans "
                             "[ktc_axiscope] ou amener T0 au-dessus et lancer AXISCOPE_SET_REFERENCE.")
        self._select_tool(n, gcmd)
        tx, ty = self._offset_target(n, self.cam_ref, gcmd)
        ref_off = self._raw_offset(self.reference_tool, gcmd)
        tz = self.cam_ref[2] + self._raw_offset(n, gcmd)[2] - ref_off[2]
        self._move_machine(tx, ty, tz)
        gcmd.respond_info("AXISCOPE : T%d au-dessus de la caméra (machine X%.3f Y%.3f Z%.3f)."
                          % (n, tx, ty, tz))

    cmd_AXISCOPE_SET_REFERENCE_help = ("Avec T0 centré sur le réticule : enregistre la position "
                                       "machine comme référence caméra.")

    def cmd_AXISCOPE_SET_REFERENCE(self, gcmd):
        self._require_homed(gcmd)
        n = self._active_tool_number()
        if n != self.reference_tool:
            raise gcmd.error("AXISCOPE : la référence se prend avec T%d (outil actif : %s)."
                             % (self.reference_tool, n))
        self._toolhead().wait_moves()
        pos = self._toolhead().get_position()
        self.cam_ref = [pos[0], pos[1], pos[2]]
        self.cam_gen = self.home_gen
        self.xy_results = {}
        self._save_var(VAR_CAM, self.cam_ref)
        gcmd.respond_info("AXISCOPE : référence caméra = X%.3f Y%.3f Z%.3f (machine)."
                          % tuple(self.cam_ref))

    cmd_AXISCOPE_CAPTURE_help = ("Avec Tn centré sur le réticule : calcule son offset XY "
                                 "par rapport à la référence T0.")

    def cmd_AXISCOPE_CAPTURE(self, gcmd):
        self._require_homed(gcmd)
        if self.cam_ref is None:
            raise gcmd.error("AXISCOPE : pas de référence, lancer AXISCOPE_SET_REFERENCE avec T0.")
        if not self._cam_session_ok():
            raise gcmd.error("AXISCOPE : la référence caméra T%d date d'avant le dernier G28 : "
                             "la reprendre (centrer T%d puis AXISCOPE_SET_REFERENCE)."
                             % (self.reference_tool, self.reference_tool))
        n = self._active_tool_number()
        if n is None or n == self.reference_tool:
            raise gcmd.error("AXISCOPE : prendre un outil autre que T%d." % self.reference_tool)
        self._toolhead().wait_moves()
        pos = self._toolhead().get_position()
        ref_off = self._raw_offset(self.reference_tool, gcmd)
        x = pos[0] - self.cam_ref[0] + ref_off[0]
        y = pos[1] - self.cam_ref[1] + ref_off[1]
        if abs(x) > self.max_xy_offset or abs(y) > self.max_xy_offset:
            raise gcmd.error("AXISCOPE : offset T%d X%.3f Y%.3f hors limite (max_xy_offset=%.1f). "
                             "Mauvais centrage ?" % (n, x, y, self.max_xy_offset))
        old = self._raw_offset(n, gcmd)
        self.xy_results[str(n)] = [x, y]
        gcmd.respond_info("AXISCOPE : T%d offset XY = %.3f, %.3f (actuel %.3f, %.3f ; delta %+.3f, %+.3f). "
                          "AXISCOPE_SAVE_XY pour l'enregistrer."
                          % (n, x, y, old[0], old[1], x - old[0], y - old[1]))

    cmd_AXISCOPE_SAVE_XY_help = "Enregistre dans KTC les offsets XY capturés (TOOL=n ou tous)."

    def cmd_AXISCOPE_SAVE_XY(self, gcmd):
        tool = gcmd.get_int('TOOL', None)
        keys = [str(tool)] if tool is not None else list(self.xy_results.keys())
        if not keys or any(k not in self.xy_results for k in keys):
            raise gcmd.error("AXISCOPE : rien à enregistrer (faire AXISCOPE_CAPTURE).")
        active = self._active_tool_number()
        for k in keys:
            x, y = self.xy_results.pop(k)
            self.gcode.run_script_from_command(
                "KTC_TOOL_OFFSET_SAVE T=%s X=%.4f Y=%.4f" % (k, x, y))
            if active is not None and str(active) == k:
                st = self.ktc.get_status()['global_offset']
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET X=%.4f Y=%.4f MOVE=0" % (x + st[0], y + st[1]))
            gcmd.respond_info("AXISCOPE : T%s offset XY enregistré : %.4f, %.4f" % (k, x, y))

    cmd_AXISCOPE_CLEAR_help = "Efface les résultats en attente (pas les références)."

    def cmd_AXISCOPE_CLEAR(self, gcmd):
        self.xy_results = {}
        self.z_results = {}
        gcmd.respond_info("AXISCOPE : résultats effacés.")

    # ------------------------------------------------------------- sexball Z
    def _probe(self):
        if self.tools_calibrate is None:
            raise self.printer.command_error(
                "AXISCOPE : [tools_calibrate] (sexball) introuvable.")
        return self.tools_calibrate.probe_multi_axis

    cmd_AXISCOPE_GOTO_BALL_help = ("Prend l'outil (TOOL=n, défaut : actif) et le place à probe_start_lift "
                                   "au-dessus du sommet de la bille.")

    def cmd_AXISCOPE_GOTO_BALL(self, gcmd):
        self._ensure_homed(gcmd)
        n = gcmd.get_int('TOOL', self._active_tool_number())
        if n is None:
            raise gcmd.error("AXISCOPE : aucun outil actif, préciser TOOL=n.")
        if self.ball_ref is None:
            raise gcmd.error("AXISCOPE : position de la bille inconnue (ball_x/y/z ou AXISCOPE_SET_BALL).")
        self._select_tool(n, gcmd)
        tx, ty = self._offset_target(n, self.ball_ref, gcmd)
        tz = self.ball_ref[2] + self.probe_start_lift + self.max_z_offset
        self._move_machine(tx, ty, tz)
        gcmd.respond_info("AXISCOPE : T%d au-dessus de la bille (machine X%.3f Y%.3f Z%.3f)." % (n, tx, ty, tz))

    cmd_AXISCOPE_GOTO_BALL_FROM_CAMERA_help = (
        "Va au-dessus de la bille par le vecteur caméra→bille appliqué à la référence XY caméra "
        "(TOOL=n, défaut : actif ; Z=ball_approach_z).")

    def cmd_AXISCOPE_GOTO_BALL_FROM_CAMERA(self, gcmd):
        self._ensure_homed(gcmd)
        if self.cam_ref is None:
            raise gcmd.error("AXISCOPE : faire d'abord la référence XY caméra (AXISCOPE_SET_REFERENCE avec T0).")
        if self.ball_vec is None:
            raise gcmd.error("AXISCOPE : vecteur caméra→bille inconnu (ball_from_camera_x/y dans [ktc_axiscope]).")
        n = gcmd.get_int('TOOL', self._active_tool_number())
        if n is None:
            raise gcmd.error("AXISCOPE : aucun outil actif, préciser TOOL=n.")
        self._select_tool(n, gcmd)
        base = [self.cam_ref[0] + self.ball_vec[0], self.cam_ref[1] + self.ball_vec[1]]
        tx, ty = self._offset_target(n, base, gcmd)
        ref_off = self._raw_offset(self.reference_tool, gcmd)
        tz = gcmd.get_float('Z', self.ball_approach_z) + self._raw_offset(n, gcmd)[2] - ref_off[2]
        self._move_machine(tx, ty, tz)
        gcmd.respond_info("AXISCOPE : T%d à la bille par la caméra (réf. X%.3f Y%.3f + vecteur %.3f, %.3f) "
                          "→ machine X%.3f Y%.3f Z%.3f."
                          % (n, self.cam_ref[0], self.cam_ref[1], self.ball_vec[0], self.ball_vec[1],
                             tx, ty, tz))

    cmd_AXISCOPE_LOCATE_BALL_help = ("Avec T0 posé juste au-dessus de la bille : localise le centre "
                                     "XYZ du sexball (TOOL_LOCATE_SENSOR) et le mémorise.")

    def cmd_AXISCOPE_LOCATE_BALL(self, gcmd):
        self._require_homed(gcmd)
        if self._active_tool_number() != self.reference_tool:
            raise gcmd.error("AXISCOPE : localiser la bille avec T%d." % self.reference_tool)
        if self.tools_calibrate is None:
            raise gcmd.error("AXISCOPE : [tools_calibrate] introuvable.")
        loc = self.tools_calibrate.locate_sensor(gcmd)
        self._lift_safe()
        self.ball_ref = [loc[0], loc[1], loc[2]]
        self._save_var(VAR_BALL, self.ball_ref)
        msg = "AXISCOPE : bille à X%.3f Y%.3f Z%.3f (machine, T%d)." % (
            loc[0], loc[1], loc[2], self.reference_tool)
        if self.cam_ref:
            self.ball_vec = [loc[0] - self.cam_ref[0], loc[1] - self.cam_ref[1]]
            self._save_var(VAR_BALL_VEC, self.ball_vec)
            msg += " Vecteur caméra→bille mis à jour : %.3f, %.3f." % tuple(self.ball_vec)
        gcmd.respond_info(msg)

    cmd_AXISCOPE_SET_BALL_help = ("Mémorise la position de la bille à la main : X= Y= Z= ou "
                                  "CURRENT=1 (position actuelle de T0, Z = sommet de la bille).")

    def cmd_AXISCOPE_SET_BALL(self, gcmd):
        pos = self._toolhead().get_position()
        cur = gcmd.get_int('CURRENT', 0)
        base = self.ball_ref or [None, None, None]
        new = []
        for i, a in enumerate('XYZ'):
            v = gcmd.get_float(a, pos[i] if cur else base[i])
            if v is None:
                raise gcmd.error("AXISCOPE : %s manquant." % a)
            new.append(v)
        self.ball_ref = new
        self._save_var(VAR_BALL, self.ball_ref)
        gcmd.respond_info("AXISCOPE : bille = X%.3f Y%.3f Z%.3f" % tuple(new))

    def _probe_tool_z(self, n, gcmd):
        if self.ball_ref is None:
            raise gcmd.error("AXISCOPE : position de la bille inconnue (AXISCOPE_LOCATE_BALL ou "
                             "ball_x/y/z).")
        self._select_tool(n, gcmd)
        if self.cam_ref is not None and self.ball_vec is not None:
            # bille = référence caméra + vecteur (suit la référence reprise à ce référencement)
            base = [self.cam_ref[0] + self.ball_vec[0], self.cam_ref[1] + self.ball_vec[1]]
        else:
            base = self.ball_ref
        tx, ty = self._offset_target(n, base, gcmd)
        # Départ au-dessus du sommet, en laissant la marge d'un outil plus long que prévu.
        start_z = self.ball_ref[2] + self.probe_start_lift + self.max_z_offset
        self._move_machine(tx, ty, start_z)
        self._run_template(self.before_probe_gcode, {'tool': n})
        self._toolhead().wait_moves()
        samples = self.probe_samples or None
        res = self._probe().run_probe("z-", gcmd, speed_ratio=0.5, samples=samples,
                                      max_distance=self.probe_max_distance
                                      + self.probe_start_lift + 2 * self.max_z_offset)
        trigger = res[2]
        self._lift_safe()          # remonte à safe_z avant de quitter la bille
        self._run_template(self.after_probe_gcode, {'tool': n})
        return trigger

    cmd_AXISCOPE_PROBE_Z_help = "Mesure le déclenchement Z de l'outil (TOOL=n, défaut : actif) sur le sexball."

    def cmd_AXISCOPE_PROBE_Z(self, gcmd):
        self._ensure_homed(gcmd)
        n = gcmd.get_int('TOOL', self._active_tool_number())
        if n is None:
            raise gcmd.error("AXISCOPE : aucun outil actif, préciser TOOL=n.")
        trig = self._probe_tool_z(n, gcmd)
        self._record_z(n, trig, gcmd)

    def _record_z(self, n, trig, gcmd):
        key = str(n)
        ref_key = str(self.reference_tool)
        if n == self.reference_tool:
            self.z_results = {ref_key: {'trigger': trig, 'offset': 0.}}
            self.zref_gen = self.home_gen
            gcmd.respond_info("AXISCOPE : T%d (référence) déclenche à Z%.4f" % (n, trig))
            return None
        if not self._zref_session_ok():
            self.z_results[key] = {'trigger': trig, 'offset': None}
            gcmd.respond_info("AXISCOPE : T%d déclenche à Z%.4f — mesurer T%d (depuis le dernier G28) "
                              "pour obtenir l'offset." % (n, trig, self.reference_tool))
            return None
        ref_off = self._raw_offset(self.reference_tool, gcmd)
        dz = trig - self.z_results[ref_key]['trigger'] + ref_off[2]
        self.z_results[key] = {'trigger': trig, 'offset': dz}
        old = self._raw_offset(n, gcmd)[2]
        gcmd.respond_info("AXISCOPE : T%d déclenche à Z%.4f → offset Z %.4f (actuel %.4f, delta %+.4f)"
                          % (n, trig, dz, old, dz - old))
        return dz

    cmd_AXISCOPE_SAVE_Z_help = "Enregistre dans KTC l'offset Z mesuré de l'outil TOOL=n."

    def cmd_AXISCOPE_SAVE_Z(self, gcmd):
        n = gcmd.get_int('TOOL')
        r = self.z_results.get(str(n))
        if n == self.reference_tool or not r or r.get('offset') is None:
            raise gcmd.error("AXISCOPE : pas d'offset Z mesuré pour T%d (mesurer T%d puis T%d)."
                             % (n, self.reference_tool, n))
        dz = r['offset']
        if abs(dz) > self.max_z_offset:
            raise gcmd.error("AXISCOPE : offset Z T%d = %.3f hors limite (max_z_offset=%.1f)."
                             % (n, dz, self.max_z_offset))
        self.gcode.run_script_from_command("KTC_TOOL_OFFSET_SAVE T=%d Z=%.4f" % (n, dz))
        if self._active_tool_number() == n:
            st = self.ktc.get_status()['global_offset']
            self.gcode.run_script_from_command("SET_GCODE_OFFSET Z=%.4f MOVE=0" % (dz + st[2]))
        gcmd.respond_info("AXISCOPE : T%d offset Z enregistré : %.4f" % (n, dz))

    cmd_AXISCOPE_CALIBRATE_Z_help = ("Calibre les offsets Z au sexball : T0 puis chaque outil "
                                     "(TOOLS=1,2,3 ; SAVE=1 par défaut).")

    def cmd_AXISCOPE_CALIBRATE_Z(self, gcmd):
        self._ensure_homed(gcmd)
        tools_param = gcmd.get('TOOLS', None)
        if tools_param:
            tools = [int(t) for t in tools_param.replace(' ', '').split(',') if t != '']
        else:
            tools = self._tool_numbers()
        tools = [t for t in tools if t != self.reference_tool]
        save = gcmd.get_int('SAVE', 1)
        self._run_template(self.start_gcode, {'tools': [self.reference_tool] + tools})
        trig = self._probe_tool_z(self.reference_tool, gcmd)
        self._record_z(self.reference_tool, trig, gcmd)
        results = {}
        for n in tools:
            trig = self._probe_tool_z(n, gcmd)
            dz = self._record_z(n, trig, gcmd)
            if abs(dz) > self.max_z_offset:
                raise gcmd.error("AXISCOPE : offset Z T%d = %.3f hors limite (max_z_offset=%.1f). "
                                 "Rien n'est enregistré pour cet outil." % (n, dz, self.max_z_offset))
            results[n] = dz
        if save:
            for n, dz in results.items():
                self.gcode.run_script_from_command("KTC_TOOL_OFFSET_SAVE T=%d Z=%.4f" % (n, dz))
        self._run_template(self.finish_gcode, {'tools': [self.reference_tool] + tools})
        lines = ["T%d : Z %.4f" % (n, dz) for n, dz in results.items()]
        gcmd.respond_info("AXISCOPE : offsets Z %s\n%s"
                          % ("enregistrés" if save else "(non enregistrés, SAVE=0)",
                             "\n".join(lines)))

    cmd_AXISCOPE_STATUS_help = "Affiche les références et résultats en cours."

    def cmd_AXISCOPE_STATUS(self, gcmd):
        st = self.get_status(self.reactor.monotonic())
        gcmd.respond_info("AXISCOPE : caméra=%s bille=%s XY=%s Z=%s offsets=%s" % (
            st['camera'], st['ball'], st['xy_results'], st['z_results'], st['tool_offsets']))

    # ------------------------------------------------------------------ status
    def get_status(self, eventtime):
        offsets = {}
        if self.ktc is not None:
            for n in self._tool_numbers():
                t = self.ktc.all_tools_by_number[n]
                offsets[str(n)] = [round(v, 4) for v in t.offset]
        return {
            'camera': self.cam_ref,
            'ball': self.ball_ref,
            'ball_vector': self.ball_vec,
            'ball_approach_z': self.ball_approach_z,
            'motors_off': self._disabled_motion_steppers(),
            'reference_tool': self.reference_tool,
            'xy_results': self.xy_results,
            'z_results': self.z_results,
            'tool_offsets': offsets,
            'session': {'camera': self._cam_session_ok(), 'z': self._zref_session_ok()},
            'tools': [str(n) for n in self._tool_numbers()] if self.ktc else [],
            'active_tool': self._active_tool_number() if self.ktc else None,
        }


def load_config(config):
    return KtcAxiscope(config)
