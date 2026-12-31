# CAD scripts

Python scripts using CadQuery. Output goes to `cad/build/`, which is not committed.

```
pip install cadquery vtk shapely pillow
```

The two manufacturer models are not in this repo. Download them and save them as:

- `cad/build/data/rs05.step`: RobStride EduLite 05
- `cad/build/data/ddsm.step`: Waveshare DDSM315

Then run, from this folder and in this order:

```
python thigh_v2.py     # hip linkage
python body.py         # chassis, shell, plate, tray, hatch
python stand.py        # desk-clamp test stand
python knee_v2.py      # knee linkage, larger wheel holes
python knee_slit.py    # knee linkage V3, cable slits (print this one)
python logo_plain.py   # trimmed top shell and lettering
python orange.py       # chassis v2, rings, stripes, leg panels
python azure.py        # vent frames and colour render
python twocol.py       # two-colour top shell
```

`inputs/` holds the original V1 linkages that the V2 parts are cut from.
