# Per-toolhead input shaper calibration for the rapid6 IDEX
#
# IDEX_SHAPER_SAVE reads the resonance CSVs that GENERATE_SHAPER_GRAPHS
# (TEST_RESONANCES) wrote to /tmp for T0 and T1, picks Klipper's
# recommended shaper for each toolhead and axis (same algorithm and
# settings as SHAPER_CALIBRATE / calibrate_shaper.py), and stages the
# arrays [T0, T1, copy, mirror] in [gcode_macro RatOS] for SAVE_CONFIG.
# Copy/mirror: best shaper for the T0 and T1 data combined.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib, os, time
shaper_calibrate = importlib.import_module('.shaper_calibrate', 'extras')

class IdexShaper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.macro = config.get('macro', 'gcode_macro RatOS')
        self.max_smoothing = config.getfloat('max_smoothing', None,
                                             minval=0.05)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('IDEX_SHAPER_SAVE', self.cmd_IDEX_SHAPER_SAVE,
                               desc=self.cmd_IDEX_SHAPER_SAVE_help)

    def _load(self, helper, path):
        # Same parsing as scripts/calibrate_shaper.py parse_log()
        np = helper.numpy
        with open(path) as f:
            header = f.readline()
        if not header.startswith('freq,psd_x,psd_y,psd_z,psd_xyz'):
            raise self.printer.command_error(
                "%s is not a resonances CSV" % (path,))
        data = np.loadtxt(path, skiprows=1, comments='#', delimiter=',')
        cdata = shaper_calibrate.CalibrationData(
            freq_bins=data[:,0], psd_sum=data[:,4],
            psd_x=data[:,1], psd_y=data[:,2], psd_z=data[:,3])
        cdata.set_numpy(np)
        if 'mzv' not in header:
            cdata.normalize_to_frequencies()
        return cdata

    cmd_IDEX_SHAPER_SAVE_help = (
        "Pick the best input shaper per toolhead from the T0/T1 resonance"
        " CSVs in /tmp and stage it for SAVE_CONFIG")
    def cmd_IDEX_SHAPER_SAVE(self, gcmd):
        rt = self.printer.lookup_object('resonance_tester')
        point = rt.probe_points[0]
        max_smoothing = gcmd.get_float('MAX_SMOOTHING', self.max_smoothing,
                                       minval=0.05)
        reactor = self.printer.get_reactor()
        toolhead = self.printer.lookup_object('toolhead')
        scv = toolhead.get_status(reactor.monotonic())[
            'square_corner_velocity']
        helper = shaper_calibrate.ShaperCalibrate(self.printer)
        configfile = self.printer.lookup_object('configfile')
        for axis in 'xy':
            paths = ['/tmp/resonances_%s_%.3f_%.3f_%.3f_t%d.csv' % (
                axis, point[0], point[1], point[2], tool) for tool in (0, 1)]
            for path in paths:
                if not os.path.exists(path):
                    raise gcmd.error("Missing %s - run GENERATE_SHAPER_GRAPHS"
                                     " (single mode) first" % (path,))
                gcmd.respond_info("Reading %s (measured %s)" % (
                    path, time.strftime('%Y-%m-%d %H:%M',
                                        time.localtime(os.path.getmtime(path)))))
            datas = [self._load(helper, p) for p in paths]
            # Combined T0+T1 data for copy/mirror (both heads move);
            # loaded again because add_data() changes the data in place
            combined = self._load(helper, paths[0])
            combined.add_data(self._load(helper, paths[1]))
            names = ['T0', 'T1', 'copy/mirror']
            best = []
            for name, cdata in zip(names, datas + [combined]):
                shaper, _ = helper.find_best_shaper(
                    cdata, max_smoothing=max_smoothing, scv=scv,
                    max_freq=shaper_calibrate.MAX_FREQ)
                gcmd.respond_info(
                    "%s %s: %s @ %.1f Hz (vibr %.1f%%, smoothing %.3f,"
                    " max_accel <= %.0f)" % (
                        name, axis.upper(), shaper.name, shaper.freq,
                        shaper.vibrs * 100., shaper.smoothing,
                        round(shaper.max_accel / 100.) * 100.))
                best.append(shaper)
            best.append(best[2])  # mirror = copy
            configfile.set(self.macro, 'variable_shaper_%s_freq' % (axis,),
                           '[%s]' % (', '.join('%.1f' % (s.freq,)
                                               for s in best),))
            configfile.set(self.macro, 'variable_shaper_%s_type' % (axis,),
                           '[%s]' % (', '.join('"%s"' % (s.name,)
                                               for s in best),))
        gcmd.respond_info(
            "Input shaper values staged for [%s] [T0, T1, copy, mirror].\n"
            "SAVE_CONFIG writes them to printer.cfg and restarts Klipper."
            % (self.macro,))

def load_config(config):
    return IdexShaper(config)
