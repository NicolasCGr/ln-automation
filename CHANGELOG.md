# GUI changes after the roadmap (claude/automation-roadmap.md covers everything up to 2026-11-19)

## 2026-12-17 (later): LN Chip Automation runs faster (window lag)
User: "the Full_auto program is running a bit slow, is there a way you can speed it up or is it just my computer?"
Profiled chip_auto --sim with the user's ErLNSuperRadiance_SlowLight.gds (5,797 outline shapes, 473,898 points).
Idle was fine (9 % of a core, loop lag < 6 ms); the lag came from four places in the program, not the PC.
Delivered chip_auto_speed.zip: chip_auto.py, chip_map.py, chip_theme.py, chip_layoutview.py (+ ln_scanview.py
from the viewer fix). Nothing else changed; look identical (preview PNGs pixel-identical except live values).
- chip_map: every update (hover onto a device, each stage position push incl. every optimizer step, every
  update_ui) was a full matplotlib redraw: outlines 120 ms + 47 rounded labels 54 ms (~150 ms total). Now blitting:
  markers (dots, stars, boxes, run area, fibre array, Q legend) are animated artists drawn over the kept layout
  picture (draw_event keeps it with its size; size change or first draw -> full draw). Hover worst lag 187 -> 7 ms.
- chip_auto.update_ui (runs on most actions and on every keystroke in a setting): re-setting the 5 step tabs'
  text re-laid out the whole notebook (~100 ms) and re-configuring ~40 buttons repainted them (~45 ms). Now
  set_opts() only applies options that change, tab text only when it changes. Keystroke 158 -> ~8 ms.
- chip_theme: ttk image elements are stretched by TILING their middle; the 48 x 48 card image (16 px middle) took
  ~2000 alpha-blended copies per card repaint. rounded(..., edge, grow) builds the image already tiled to e.g.
  960 x 960 (pixel-identical result), element_create(width=, height=) keeps the old minimum size. Step switch
  300-600 -> 30-120 ms; startup 1.6 -> 0.9 s.
- chip_layoutview: live ruler and the fibre / picked-device markers blitted (ruler drag 30 moves 5.5 -> 0.7 s,
  no full redraws); outlines and names culled to the view + half a view margin (wheel zoom 160 -> 44 ms, pan
  zoomed in 160 -> 41 ms; whole-chip pan still ~160 ms). The 600 ms follow-the-fibre tick blits instead of a full
  redraw (it redrew every 600 ms during optimizing / runs).
- Sim GUI workflow (incl. a run of 8, time x0.02): 81 -> 67 s wall, CPU 36 -> 22 s. On the real setup a run is
  mostly hardware time (sweep, ~27 s download of 1.07 M samples per scan over the DLC link, optimizer motion
  7-10 s per axis scan), which this does not change; the GUI no longer competes for the Python lock with the run.
- Tests: ln_gds 83, chip_session 19, chip run 43, layout window 11 (sample2 and the user's GDS), GUI workflow 79.
- Not changed / possible next steps: laser recorder download in 8192-sample requests (bigger requests untested on
  the DLC pro); encoder reads after every optimizer step (left as is: real cost unknown, display only).

## 2026-12-17: scan viewer fixed for scans saved with one detector
User: scans stopped opening in the viewer, maybe because of the detector choice; with one detector chosen, the scan
must still open in the viewer on its own.
- Cause (ln_gui.log, 12-17): every "could not open the scan viewer ('NoneType' object is not subscriptable)" came
  from ln_scanview.ScanViewer._refresh -> decimate(x, y=None). The user saves "Detector 2 only"
  (scan_save_dets "2"), so detector 1 is None in the result (ScanResult.keeping) and in the file. The 12-08 viewer
  treated only detector 2 as optional and always drew detector 1. Failed for Open in viewer / clicking the plot,
  Open a saved scan... (the file itself read fine) and the Detectors tab's viewer. "Detector 1 only" and "both" worked.
- Fix, only ln_scanview.py changed: ViewData.detectors ([1, 2] / [1] / [2]); the viewer makes one axis per detector
  in the scan (one detector = one plot in its colour, no One plot / Stacked switch); zoom, wheel, Whole scan, Fit Y,
  row click go through self.main (the first axis) instead of axes[1]; header says "detector 2 only (detector 1 was
  not saved)"; finder title "Peaks (detector 2; detector 1 not in this scan)" (finder already skipped a missing
  detector); a scan with no detector column raises a clear ValueError instead of an empty window.
- The same file goes into the LN Chip Automation folder (its ln_scanview.py was identical, same bug).
- Tests (sim, xvfb): viewer 59 checks (1.07 M-sample scan saved 2 / 1 / both, from memory and from the file: axes,
  lines, zoom, Fit Y, readout, wheel, Whole scan, finder rows, row click, both modes; the original file reproduces
  the TypeError for "2" only). ln_gui --sim 25 checks: scan with each save choice, then Open in viewer, Open a saved
  scan..., Detectors tab Open in viewer (zoomed); no "could not open the scan viewer" in the log.
- Second upload batch (supply_diagnose.py, q_gui.py, ring_q.py) not involved; ring_q.py is the same as before.
  q_gui.py (separate Q window) still reads the signal column by position: on a one-detector file "Fine In 2
  (column 3)" does not exist, so choose column 2 there (the control panel's Q tab finds the column by name).

## 2026-12-09 (afternoon): LN Chip Automation - fibre array rules, layout window, Q factors, new look
User: (1) the fibre array has 4 fibres (1-4 left to right), input = fibre 2: on 4-grating devices the input is the
2nd grating, on 2-grating devices the left one; output on 2-grating devices = the right grating; 4-grating devices
with an odd number of rings are measured on fibres 1 + 3, even on 3 + 4 (the input does not change; "edit the sheet
to incorporate that"; note the output cables must be moved between odd and even devices). (2) a separate layout
window to zoom and measure distances with a ruler; a Q factor tab after Run to compare the chips' Q. (3) a nicer,
less boxy look (colour, rounded), with an example PNG - lower priority.
Delivered chip_auto.zip (12 files: chip_auto, chip_map, chip_session, chip_layoutview NEW, chip_q NEW,
chip_theme NEW, ln_gds, ln_hardware (12-09), ln_row, ln_scanview, ring_q; the user's own ln_optimizer.py stays) and
5 preview PNGs. No new packages (Pillow comes with matplotlib; gdstk as before).
- ln_gds: Device.ref = INPUT grating (input_index 1 for >= 3 gratings, 0 for 2); fibre_xy(k) = ref + (k-2)*250 um
  along layout x; rings counted per 4-grating device (count_rings: rasterize the device's shapes at 1 um with Pillow,
  run-length union-find of enclosed background regions, holes >= 3000 um2 and >= 40 um wide/tall = rings; letters'
  holes ~1000 um2). Both chips: A 1, B 2, C 4, D 8, E 1, G 1 ring(s); F/H spirals 2 gratings. outputs: (3,) for 2
  gratings, (1, 3) odd, (3, 4) even, None if rings not found. cabling_plan(devices, snake, group): row order; with
  group, devices served by the first cabling first (spirals with them), then the others -> one cable change
  (Sample2 all: C, B, F/H, D on 3 + 4, then A, G, E on 1 + 3; change before A0). Layout.row_table() for the sheet;
  Layout.full = every point of the shapes (viewer). Profiles carry ref="input-grating"; older calibration points
  are dropped with a message (they referred to the leftmost grating).
- chip_session: plan_run(..., group) -> RunPlan.cabling; cable_changes(); sample_info() -> summary columns device,
  gratings, rings, input_grating, output_fibres, cables_on; height report uses the whole array footprint
  (-250 / +500 um in layout x).
- ln_row (additive): RowConfig.sample_info (extra summary columns); RowIO.before_sample(i, r) called before moving
  to each sample (bias at 0 V), may wait / raise Aborted.
- chip_auto: step 1 "Rows of this chip" sheet (row, devices, gratings, rings (odd/even), input, measure on), device
  card (kind, input grating (fibre 2), measure on fibres); step 3 "Group by output cables" (default on) and the run
  order shown per cabling; checklist line "Output cables on ... to start; the run pauses once ..."; run confirmation
  says the same; before the first device of the other cabling the run pauses (window raised + bell, OK / Cancel
  dialog "Move the output cables from fibres 3 + 4 to fibres 1 + 3"); Cancel stops the run. Map: fibre array (4 dots,
  fibre 2 filled), picked device's input (magenta ring) and output gratings (green rings), names coloured teal (odd) /
  purple (even).
- chip_layoutview.LayoutWindow ("Layout window" on the map card): filled shapes, every point drawn when zoomed in
  (< 2.5 mm view), own equal-scale view (µm per pixel), wheel zoom about the pointer, drag / right-drag pan, Fit,
  Ruler mode (drag or click-click, ends snap to gratings / device centres within 14 px, Snap toggle), rulers listed
  (length, dx, dy; Delete, Show it, Clear), "Between devices" (input-grating distance, e.g. C0 -> C5 = 5000 um,
  C0 -> A0 = 1300 um), scale bar, readout of x/y and the device under the pointer, follows the main window (fibre
  array, picked device), double-click picks a device. Keys F, +/-, R, P, Esc, Del.
- chip_q (step 5 "Q factors"): QFitter = ln_qtab's worker (ring_q.fit_job in a spawn process, fallback in-process;
  Q_results.csv / Q_summary.csv upserted next to the scans). Fit options fold into one line ("Edit options");
  defaults as the control panel's Q tab (detector 1, 1529.4-1530.5 nm, MinDepth 0.2, StepWindow 0.012, under).
  Chart: every resonance (small dots) + each device's best (highest Q_L not suspect, big dot), grouped by row,
  coloured by parity, log scale, quantity Q loaded / intrinsic / bus; "Colour the map by it" (viridis, log). Table:
  one line per device (rings, #res, λ0, Q_L ± err, Q_i, ER, suspect) with all resonances below; picking a line picks
  the device; "Fit details..." window (◀ ▶ through devices, all resonances, up to 4 fit plots). Damaged / not scanned
  devices are listed with the reason. Settings q_* saved.
- chip_theme: own ttk theme "chipauto" (parent clam) with Pillow-drawn rounded images: buttons (default / Accent /
  Danger / DangerSoft / Ghost / header buttons), fields and comboboxes (accent border on focus), check boxes, radio
  buttons, segmented toggles, cards with soft shadow (Card.TFrame), panels (labelframes with the title above),
  rounded progress bar; Inter / Segoe UI fonts; Treeview 25 px rows, quiet headings. Header = gradient (blue ->
  violet) with title, chip / calibration line, instrument status pills, RUNNING / SIMULATION badges, and Bias OFF +
  STOP buttons (moved from the live card). Step bar: 5 numbered circles (green ticks when done, sliding highlight
  animation, click to open). Busy instruments' dots pulse. Pages scroll when taller than the window (ScrollPage),
  Run checklist folds into one line during / after a run, power sparkline with filled area. Window opens at up to
  1600 x 1040 (screen minus margins). Without Pillow: flat fallback (and no ring counting).
- Tests (sim): ln_gds 83, chip_session 19, chip run 43 (grouped cabling, before_sample once before E5 with bias
  0 V, summary columns), layout window 11, GUI workflow 79 (row sheet, device text, cable dialog once, Q fits for 7
  scans + damaged noted, Q_results.csv, map by Q, details window, layout window); tests/showcase.py makes the
  preview PNGs. GUI test needed waits for the (now ~1 s) GDS load.
- Assumptions to confirm in the lab: fibre pitch 250 um = grating pitch; fibre 1 sits on the layout's LEFT
  (lowest x) grating (if the chip is mounted turned 180 deg, odd/even outputs swap sides); which detector / power
  meter goes on which output fibre is left to the user (the pause dialog only names fibres); Q fit uses detector 1
  by default (set it to the through-port detector).

## 2026-12-09: scan shape (sawtooth / triangle) in the control panel
User: the grad student added a scan shape choice ("once going forwards, going forwards and back") to an older copy;
bring it into the current files and keep everything else. The grad student's change = two add-on files written
against the pre-11-19 code: ln_hardware_both_scans.py (TopticaScanner subclass, scan(..., triangular), sets
ws.shape, check_triangle) and ln_gui_photoref.py (App subclass, Shape combobox, triangle save path, no Q fit).
They do NOT work with the 12-08 ln_hardware (scan split into sweep/fetch): use the merged files, not the add-ons.
- Only ln_hardware.py and ln_gui.py changed (the user's 12-08 files otherwise unchanged).
- ln_hardware: Scanner.scan/sweep(..., triangular=False). TopticaScanner._sweep ALWAYS sets
  laser1:wide-scan:shape (WIDE_SCAN_SAWTOOTH 0 / WIDE_SCAN_TRIANGLE 1) and reads it back (HardwareError if
  refused): the DLC keeps the last shape, so after a triangle from TOPAS or the grad student's GUI a "sawtooth" would
  silently be a triangle. Triangle duration x2 (timeout 2x that + 30 s). After the download of a triangle,
  check_triangle logs whether the wavelength goes to the far end and back (forward / back sample counts); data kept
  either way. triangle_turn(wl) = index of the turning point or -1. SimScanner records begin -> end -> begin.
- The same new ln_hardware.py also goes into the LN Chip Automation folder (its old copy differed only by a trailing
  newline). Without it, a triangle scan from the control panel would leave the DLC on triangle and the next chip run
  would record triangles. chip_auto tests pass with it (session 14, chip run 40, GUI workflow 59).
- ln_gui, Laser scan tab: "Shape" box under From / to / Speed: "Sawtooth (forward only)" / "Triangle (forward and
  back)", with a hint (path and time, "2x the rows; not Q-fitted"); setting scan_shape. Triangle: file saved in
  acquisition order (forward then back, ~2x rows), log "Triangle scan 'X' saved ... acquisition order", plot shows
  the two legs (back leg lighter), name "(triangle)", NOT sent to the Q factor / Detectors tabs (log: "automatic Q
  fitting and detector check skipped (split the legs before fitting)"). The viewer opens triangle files (re-sorted
  by wavelength, both legs merged; the dip list's file row tells which leg).
- The Row always scans sawtooth (Row tab info says so when Triangle is selected).
- Tests (sim / fake DLC): hardware 19 checks (shape set even when the laser was left on triangle, refused shape,
  check_triangle, sim legs, file order), GUI 24 (triangle + sawtooth scans, plot, Q / Detectors skipped, settings
  restore), sim Row of 2 after a triangle scan: both sawtooth, both Q-fitted.
- NOT yet on the real DLC pro: whether wide-scan progress / state behave the same over both legs (the grad student's
  code used the same polling, so expected), and the real triangle sample count.

## 2026-12-08 (evening): LN Chip Automation - a separate program for the chip runs
User: "make it so that the full automation program is in a separate GUI ... keep it clean and easy to understand.
I will upload all of the files you create to a new folder." The control panel (ln_gui.py) stays as it is; the new
program lives in its own folder (suggested name ln_chipauto). Only one of the two can hold the instruments at a time.
- Files for the new folder: chip_auto.py (window), chip_session.py (layout / calibration / tilt / selection / run plan,
  no Tk), chip_map.py (map widget), plus copies of ln_hardware.py, ln_row.py, ln_gds.py, ln_scanview.py, ring_q.py
  (identical to the control panel's latest). ln_optimizer.py = the user's own copy from ln_autoalign (a missing file
  gives a clear dialog instead of a crash). Delivered as chip_auto.zip. Run: `py -3.12 chip_auto.py` (--sim works).
  Own settings chip_auto_settings.json, log chip_auto.log, profiles chip_profiles/ in that folder.
  (Superseded in layout and look by the 12-09 afternoon version above.)
- Layout (1440 x 960, min 1300 x 880; the old GUI is 800 x 980 so the lab screen is >= 1080 tall):
  top = Instruments (4 connect buttons with LEDs, Connect all, Home motors..., Settings...) + Live (power + 30 s
  trace + max, stage X / Y + homed, detector 1 / 2 volts, bias CH1 / CH2 readback, STOP, Bias OFF);
  left = chip map (hover shows the device, click picks, Ctrl/double-click adds / removes) with legend and the picked
  device bar under it (name, row / position, predicted stage position, Go to + "then optimize", Add / Remove from
  scan); right = numbered step tabs that get a tick when done: 1 Chip (load GDS, layer, row names),
  2 Calibrate (how-to, arrow pad + step, Optimize, calibration points table + optional heights, fit / tilt text),
  3 Scan setup (devices: All / None / row / column + snake order; laser scan range / folder / prefix / detectors;
  bias channel / range / step / wait / current limit / target power or voltage / skip; damaged-below, margin,
  overlap saving), 4 Run (checklist, Run N devices / Stop, progress with time left, a line per device, last-scan
  plot, viewer / open saved scan / open folder); bottom = log. Settings dialog: optimizer, motion speed / accel,
  arrow inversion, power meter wavelength / averaging, detector names.
- Behaviour identical to the Chip tab (same ln_gds / ln_row code). Extras: Bias OFF switches both outputs off and also
  stops a run; the supply is re-read right after a run (shows 0 V at once); clicking a result line picks that device.
- Tests (sim, in the new folder's tests/): test_session 14, test_gds 71, test_chip_run 40, GUI workflow 59 (Connect
  all, arrows, calibrate A0/A5/E0 with heights, Go to + optimize, select row C + E4/E5, run 8 with C2 damaged, viewer,
  settings, Bias OFF stops a run, restarts un-homed / homed with 2-point calibration).

## 2026-12-08 (later): Chip tab - scan the devices of a chip from its GDS layout
User asked for a program that reads the GDS and scans each chip automatically, running on its own (no Claude
needed at run time: it is plain Python on the lab PC). New files ln_gds.py + ln_chiptab.py; ln_row.py and ln_gui.py
changed. Needs `py -3.12 -m pip install gdstk` (gdstk 1.0.2 has a cp312 win_amd64 wheel; the rest of the GUI works
without it). Tab "Chip" sits right after Row. (Superseded for daily use by the separate LN Chip Automation program
above; the Chip tab stays in the control panel only if the user copied those files. On 2026-12-09 the user's
ln_autoalign files were the 12-08 versions WITHOUT the Chip tab.)
- Reading the GDS (ln_gds.read_gds): top cell flattened ($$$CONTEXT_INFO$$$ skipped), default layer = the one with
  the most shapes (2/0 on Sample2, 1/0 on ErLNSuperRadiance). Shapes whose bounding boxes touch (1 um) = one device;
  groups < 100 um tall or with < 2 gratings ignored (labels). Gratings = lowest points of a device (all gratings point
  -y), points within 60 um merged (ErLNSuperRadiance's last tooth gives 2 low points). Rows = devices whose gratings
  are on one line (2 um), numbered from the bottom; columns from the left. Device position = leftmost grating (GC1,
  input) - CHANGED 12-09: now the input grating (fibre 2). Both GDS files: 47 devices, 4 gratings per add-drop, 2 per
  spiral, 250 um apart. Known layouts recognised by row offsets + counts and named automatically: Sample2 rows C, B,
  A, G, F/H, D, E (bottom to top); ErLNSuperRadiance A, B, C, D, G, F/H, E. Others get R1, R2, ...; rename under the
  map ("F/H" alternates F0, H0, F1).
- Calibration: user aligns + optimizes on a device, picks it, "Add as calibration point" (stage X/Y read from the
  encoders). Fit = rotation + uniform scale + shift, maybe mirrored (stage X or Y reversed vs the layout). 3 devices
  not on one line decide the mirroring themselves (no need to confirm X/Y directions) and it is saved
  (chip_mirrored) so later chips need only 2 (e.g. A0 + A5). Residuals shown ("Off fit"); > 5 um warns, > 50 um
  refused (probably the wrong device); scale off > 1 % warns; devices < 2 mm apart warn. A new point > 100 um from
  the prediction asks first. Sim: 3 points -> every device predicted within ~2 um.
- Height / tilt (user worried about the fibre hitting the sample: the stage Z is not flat; Z is NOT motorized, the
  software never changes the fibre height): optional fibre-height reading per calibration point (um or mm; setting
  "bigger reading = fibre higher/lower"). 3 heights not on one line -> plane: tilt in um/mm along layout x / y and
  the height spread across the chip. Run confirmation: highest corner of the run area, how much higher than the lowest
  selected device, the reading to set; > 30 um warns (level the chip or run fewer rows). Go to (> 300 um) asks first
  and says whether the target is higher or lower. Real fix = level the chip or a motorized Z (3rd Z825B + KDC101):
  then lift-move-lower with tilt compensation could be added.
- Safety: every automatic move stays inside an area (layout coords) = bounding box of the selected devices + the
  fibre's start + margin (default 150 um, minimum 100 = the optimizer's own box). Each move goes X-first or Y-first,
  whichever keeps the L-corner inside; if neither (chip turned a lot), a staircase of 2, 4, ... 64 steps
  (ln_gds.plan_path). A target outside -> the run stops before moving there. The area is drawn dashed on the map.
- Run selected: the Row runner with RowConfig.targets (predicted stage positions), layout_xy, seed_offsets (offsets
  at the calibration devices), summary_prefix "chip"; RowIO.plan_path. Every sample is moved to (the first too);
  each prediction is corrected by the optimizer's offset on the NEAREST device already done (or calibration device).
  Same optimize -> bias -> sweep -> background save as the Row; settings from the Row / Laser scan / Optimize tabs.
  Order row by row from the bottom, every other row right to left (option). File names = prefix + device name
  (e.g. T8_C0.csv). Progress in the Row tab's table; map colours devices (blue selected, green scanned, red
  damaged / failed). Summary chip_<first>-<last>_<date>.csv gets predicted_x/y_um and moved_to_x/y_um columns
  (appended at the end).
- Map: layout outlines + die outline, names, input-grating markers, calibration stars, the fibre (+), current device
  box; click = pick, Ctrl/Shift/double-click = add/remove; All / None / Its row / Its column / +/- it.
- Persistence: chip_profiles/<gds name>.json next to the scripts (row names, calibration points with homed flag,
  selection, current device). Positions only valid while the K-Cubes keep their counters: un-homed connect or first
  homing clears the calibration; points taken homed are restored after a restart if the motors are still homed.
- ln_gui.py: Row start split into _row_cfg(names) + start_row(cfg, plan_path, on_result, on_done, title); last_pos
  kept from _push_positions; chiptab hooks on motor connect / disconnect / homing.
- Tests (sim; in the repo's tests/): test_gds.py 71 checks (both GDS files, fits incl. mirrored / 2-point / wrong
  device, plane, staircase paths), test_chip_run.py 40 (hidden placement turned 0.8 deg + mirrored, calibrate on
  A0/A5/E0 with the optimizer, run 7 devices incl. a damaged one, unsafe target refused, plain step row), GUI test 51
  (calibrate with heights, Go to + optimize, run 8, restarts un-homed / homed), plain Row run from the Row tab.
  The Q tab's spawn worker re-imports the main script: GUI test scripts need an `if __name__ == "__main__"` guard.
- NOT yet on the real setup: X/Y directions (the fit finds them), real alignment accuracy of the calibration, how
  well device positions match the GDS on the real chip.
- User's plan (2026-12-08): calibrate by aligning the first and last chip (A0 and "_8"; Sample2's last column is 5,
  gap 0.8 um) - advised to add a third device in another row the first time.

## 2026-12-08: choose the saved detector(s); Row saves while optimizing the next sample
- Laser scan tab, Detectors box: "Save in the file: Both detectors / Detector 1 only / Detector 2 only"
  (setting scan_save_dets; also used by the Row). Both = byte-identical to TOPAS "Export data" as before;
  one detector = `"CTL Set Wavelength (nm)";"Fine In 2 (V)";` (wavelength + that column, same number format).
  The laser still records both; only the file changes. A chosen detector that was not recorded is refused.
- Reading files back goes by header name, not position: viewer / Detectors tab (ln_scanview.detector_columns),
  Q factor tab (finds the "Fine In k" column; a file without the chosen detector -> "not fitted: Fine In 1 was not
  saved in this file"). The separate Q window (q_gui.py) still reads by position.
- Row pipelining (ln_row, RowConfig.overlap_save, Row tab box "Save each scan while moving to and optimizing the
  next sample (faster)", on by default, setting row_overlap): Scanner.scan split into sweep() (the Wide Scan,
  samples stay in the recorder) and fetch() (download). Per sample: optimize -> bias -> sweep -> read target again
  -> bias 0 V -> hand the download + CSV write to a background thread -> move to and optimize the next sample.
  The next sweep waits until the previous download is done (the recorder would be overwritten); in
  detector-voltage bias mode the bias also waits (detector readings need the laser connection). Writing the file
  may overlap the next sweep. Table shows "saving (downloading)" / "saving (writing the file)". Stop: the scans
  already swept are still downloaded and saved. A failed download stops the row: that sample "error" ("scanned but
  NOT saved"), the next "stopped". Summary written after the last save; log says how long the row waited for
  downloads. --sim: SIM_DOWNLOAD_S = 20 s (x SIM_TIME_SCALE).
- Tests (sim): file / read-back / Q column checks, row pipeline (overlap order, no sweep before the previous
  download, voltage mode never reads a detector during a download, Stop, failed download), GUI test 21 checks.
  Sim row of 5: 20.8 s overlapped vs 24.7 s sequential (real gain = the download + write time per sample, up to
  the optimize time). NOT yet on the real DLC pro: whether the recorder keeps the data intact while the stage moves
  and the laser parks after the sweep (expected), and the real download time.
- Working copy was rebuilt from the delivered files on 2026-12-08 (container replaced); older test suites from
  /tmp were lost and not recreated.
