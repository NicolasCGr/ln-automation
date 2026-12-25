# Notes for Claude Code

Two Tkinter programs that control an Er:LN photonic device characterization setup. They run on the lab PC
(Windows, Python 3.12 via `py -3.12`). This repo is also edited on a Mac, which has no instruments.

- `ln_autoalign/`: control panel `ln_gui.py` (+ ln_hardware, ln_row, ln_qtab, ln_dettab, ln_scanview,
  ln_optimizer, ring_q, q_gui and older test / diagnose scripts).
- `chip_auto/`: LN Chip Automation `chip_auto.py` (+ chip_session, chip_map, chip_layoutview, chip_q,
  chip_theme, ln_gds and copies of ln_hardware, ln_row, ln_scanview, ring_q, ln_optimizer).

Rules
- Try every change with `--sim` (simulated motors, power meter, laser, supply); say what was and was not
  tested. Real-hardware behaviour can only be checked in the lab.
- `ln_hardware.py`, `ln_scanview.py` and `ring_q.py` exist in both folders and should stay identical:
  change both copies together.
- `ln_row.py` also exists in both folders but the two differ on purpose (the `chip_auto` copy has the chip-run
  additions): apply shared fixes to both by hand and never copy one over the other.
- `ln_optimizer.py` is the user's own file: do not rewrite it.
- Flag any change to instrument commands (DLC pro parameters, Kinesis calls, SCPI) clearly; they cannot be
  tested here.
- Scan files are TOPAS "Export data" CSV: `;`-separated, one header row, columns wavelength (nm), Fine In 1 (V),
  Fine In 2 (V); a file saved with one detector has only the wavelength and that detector's column.
- Add an entry to `CHANGELOG.md` (newest first) for each change: what changed, why, how it was tested.
- Keep the GUI responsive: no full matplotlib redraws on hover / position updates (blit), configure widgets only
  when a value changes (see the 2026-12-17 entry in CHANGELOG.md).
