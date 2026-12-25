# LN characterization automation

Control software for the Er:LN photonic device characterization setup (Goldschmidt lab, UIUC):
Thorlabs Z825B / KDC101 X-Y stages, Thorlabs PM100D2 power meter, TOPTICA DLC pro (Wide Scan, detectors on
Fine In 1 / 2) and a Siglent SPD3303C bias supply.

| Folder | Program | Start (lab PC) |
|---|---|---|
| `ln_autoalign/` | Control panel: motors, optimizer, laser scans, Row, Q factor tab, Detectors tab, scan viewer | `py -3.12 ln_gui.py` |
| `chip_auto/` | LN Chip Automation: reads the chip's GDS, calibrates on 2-3 devices, scans every selected device | `py -3.12 chip_auto.py` |

Both start with `--sim` to run with simulated instruments (works on any computer, e.g. a Mac:
`python3 ln_gui.py --sim`).

Install the packages once: `py -3.12 -m pip install -r requirements.txt`.

Scans, logs, settings files, chip calibrations and GDS layouts are not in git (see `.gitignore`); they stay on
the lab PC. `CHANGELOG.md` lists every change and how it was tested.

## Everyday git

```
git status                      # what changed
git diff                        # the changes themselves
git add -A
git commit -m "what and why"
git push                        # to GitHub
git pull                        # get the latest (e.g. on the lab PC)
```

Going back:

```
git log --oneline                              # history, newest first
git restore ln_autoalign/ln_gui.py             # throw away uncommitted changes to a file
git restore --source=<commit> <file>           # a file as it was in an earlier commit
git revert <commit>                            # undo one commit (history is kept)
git tag lab-ok-2026-12-17 && git push --tags   # mark a version that worked on the real setup
```
