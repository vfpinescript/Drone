# CaveWren: a light, quiet, fibre-linked camera drone

![CaveWren](figures/hero.png)

**[What it costs, with links](COST.md)** | [Where the fibre plugs in](figures/fibre_labelled.png) | [Cameras](figures/turret_labelled.png) | [Electronics](figures/inside_labelled.png) | [Exploded view](figures/explode.png)

**Status: a complete design on paper. Nothing here has been built or flown.** Every performance figure is calculated.

| | No cameras | With camera turret | At the 500 g payload limit |
|---|---|---|---|
| Take-off weight | 1054 g | 1247 g | 1554 g |
| Hover time (80 % of battery) | 47 min | 38 min | 28 min |
| Maximum thrust / weight | 3.3 | 2.9 | 2.3 |
| Noise at 10 m, this rotor | 33.4 dBA | 34.9 dBA | 36.9 dBA |
| Noise at 10 m, stock 16x5.4 carbon prop | 36.0 dBA | 37.6 dBA | 39.9 dBA |
| Noise at 10 m, stock 15x5 carbon prop | 36.9 dBA | 38.7 dBA | 41.1 dBA |

**Is it quiet?** Quieter than stock props: very likely (72 of 72 model variations, by 2.5 to 8 dB; `analysis/quiet_check.py`). Quiet in absolute terms:
unproven. The same variations put this rotor anywhere from 31 to 54 dBA. Motor whine and blades passing the arms are not modelled, and NASA
found motors an important source on small drones (https://ntrs.nasa.gov/citations/20160009054). Measure one motor and prop with a sound meter first.

## What it is
- 604 mm motor-to-motor quad, four 16 inch three-blade rotors turning slowly (about 1860 rpm with the cameras).
- Motors: 4x T-Motor/LIGPOWER MN4004 KV400. Battery: 4S1P Molicel P50B 21700 (72 Wh).
- 500 m of single-mode G.657.A2 fibre (0.25 mm), on a spool carried by the drone so the laid fibre never drags.
- Metal-printed (AlSi10Mg): hub halves, motor mounts, spool flange and truss, turret plates and yokes. 127 g in total.
- Nylon-printed: body shell, battery hatch, tray, spool core, fibre guide, camera pod. Clear cover: PETG or polycarbonate.
- Carbon tube arms. `arm_metal_option` is a drop-in printed version, but it adds 25 g and lowers the arm's
  resonance from 64 to 49 Hz. The motors reach 49 Hz near full throttle, so carbon is the better choice.

### Cameras (three-axis stabilised turret, about 193 g, of which 123 g is estimated)
| | Sees | Modelled on |
|---|---|---|
| Thermal | heat, no light needed | 256x192 USB core, 21 mm, 9 mm germanium lens, under 10 g |
| Infrared | grey picture in total darkness, lit by 8 built-in 850 nm LEDs | IMX462 USB board **without** IR-cut filter, 850 nm band-pass |
| Night vision | colour in very low light | IMX462 MIPI board, 24x25 mm, M12 lens |

The LED lamps are invisible but intense: do not stare into them close up.

## Check before you print or order
1. **Motor bolt pattern.** I could not confirm it. The mount has slots for M3 on any 16-25 mm circle; measure your motor.
2. **Rotor centre holes.** Assumed 4 mm shaft and two M3 holes 12 mm apart. Compare with the adapter supplied.
3. **Metal.** Masses and stresses assume AlSi10Mg powder-bed printing, stress relieved. Steel would be about 3x heavier.
   Walls go down to 0.8 mm (hub skin, motor-mount sleeves). Confirm your printer can hold them.
4. **Tube fit.** Sockets are 12.15 mm for a 12 mm tube. Print one motor mount first and test the fit.

## Rotors: do not print them in plastic or metal
Root bending is about 86 MPa at full thrust, above what printed nylon-carbon survives (about 50 MPa). The blades are meant for
moulded carbon. **Start with stock T-Motor 16x5.4 carbon props**: about 3 dB louder than this rotor by the same model, ready to fly.
Spin any home-made rotor behind a barrier to 3800 rpm (1.5x the load at 3125 rpm maximum) before it goes near a person.

## Fibre link
Drone: three cameras -> Radxa ZERO 3E (video encoding + `fibre_bridge.py`) -> Ethernet -> media converter with SFP module -> blue LC plug -> fibre.
Ground: fibre -> matching converter -> laptop with QGroundControl and a USB gamepad. Video over RTSP, control over MAVLink.
- Buy a matched pair of **single-mode, single-strand (BiDi) LC** SFP modules (one 1310/1550, one 1550/1310) and two small SFP-to-Ethernet converter boards that run from 5 V. The guide's multimode kit
  and patch cord are for a rover and far too heavy.
- The bare fibre needs a connector pigtail fusion-spliced on each end.
- Addresses: ground 10.0.0.1, drone 10.0.0.2. Run `fibre_bridge.py --serial /dev/ttyS3 --ground 10.0.0.1:14550`.
- Keep bends above 7.5 mm radius; the spool core is 20 mm and the pigtail guide 11 mm at its tightest. The fibre breaks at around 8.5 N or more, flight tension is about 0.1-0.4 N.
- Never look into a live fibre end, and wear eye protection: glass shards are nearly invisible.

**A fibre can still snap**, most likely on a cave corner or if the drone backs over its own line. Then the drone lands by itself after 2 s.
A backup radio receiver lets you take over with a handset when in radio range. Fly out and back along one route, and collect all the fibre.

### Connecting the fibre
1. Bench, once: fusion-splice the bare fibre to a 0.9 mm LC/UPC pigtail (about 26 cm). Seat the splice sleeve in the hollow spool core.
2. Bolt the spool flange to the truss under the tail; fit the clear cover with six screws.
3. Press the yellow pigtail into the orange guide from the side.
4. Remove the dust caps. Push the blue LC plug into the metal port at the tail, latch upwards, until it clicks.
5. Power up. The FIBRE light should come on. Its 5 V comes from the two-pin plug marked FIBRE on the power board below.

## Assembly order
1. Wind 500 m onto the spool core (40 mm) under light, even tension; it ends near 53 mm diameter.
2. Clamp the four arms between the hub halves with 16x M2.5 screws. Slide the arm cuffs on first. Do not force the 0.3 mm gap shut.
3. Fit motor mounts, motors and legs. Pull motor wires through the arms. Diagonal rotors turn the same way.
4. Bolt the spool truss under the rear of the hub (rear clamp screws and side rail bolts), then the spool.
5. Hang the turret from the front and two side rail bolts.
6. Fit the tray: motor controller, flight controller and video computer in front, battery in the middle, power board and fibre converter at the tail.
7. Connect looms, then the body shell. With the turret the design balances on the hub centre (calculated). Without it the balance moves 8 mm aft,
   which the flight controller can trim; slide the battery forward as far as it goes.

## Power board
52 x 40.5 mm, two layers. Sits under the tail, below the fibre converter. Two separate 5 V / 2 A supplies, so a faulty payload cannot take down the control link.
KiCad: 0 rule violations, 0 open connections, matches its schematic. The circuit itself has not been bench-tested. Order the smallest quantity.
The PAYLOAD plug also carries **raw battery voltage (up to 16.8 V)** on pin 2.

## First flights
1. Props off: check link, video, motor directions, and that pulling the fibre triggers LAND.
2. Load `cavewren.param`, calibrate everything, then hover outdoors with no payload and no fibre. Autotune.
3. Add fibre, then payload in steps. Measure real hover time. Only then consider a cave, which has no GPS: position comes from the
   downward camera and laser, which need light and a textured floor (add a small LED), and are good to about 8 m height.

Outdoors, fibre does not exempt you from drone rules. In the EU home-built drones of this weight fly in subcategory A3: in sight, below 120 m,
away from people and built-up areas, with registration and the online test. So you probably **cannot fly it by your neighbours** there, however quiet it is.
Check your own country. Thermal cameras see people who think they are unseen: do not point it at neighbours.

## How the numbers were made
- **Rotor:** XFOIL polars (64 sections) -> PyTorch surrogate (held-out lift error 0.035, drag 8.5 %) -> blade-element model -> gradient descent
  over chord, twist, camber and rpm for 13-17 inch, 2-4 blades. Predicted thrust is within 3.5 % RMS of T-Motor's published tables (stock blade
  shapes estimated). Torque read 10-11 % low, so all power figures are raised 12 %.
- **Frame:** BESO + CalculiX on 6368 elements, 70 % of the free hub skin removed; outline smoothed and rebuilt in FreeCAD, then the real CAD was re-analysed:

| Load case | Peak stress, 2 mm mesh | 3 mm mesh |
|---|---|---|
| Full thrust, 1.5x factor | 46 MPa | 44 MPa |
| Full roll command | 47 MPa | 50 MPa |
| 30 N landing on one leg | 57 MPa | 61 MPa |
| Prop strike twist | 17 MPa | 17 MPa |

  Printed AlSi10Mg yields at roughly 230 MPa. Roll and landing cases assume the motors' inertia carries its share; if the centre were rigidly held,
  roll would reach 266 MPa. So never clamp the body and push on an arm. Crashes, vibration fatigue and print defects are not modelled. Only the hub and motor mounts were stress-checked: **the turret yokes, spool truss and body shell were not.**
- **Not modelled:** blade bending/twist in flight, rotor-arm interaction noise, motor whine, forward flight, wind.

## The 3D model
Every part is modelled in FreeCAD; `cad/clash_report.txt` lists remaining overlaps. They are screws in threads, the ferrule in its sleeve and hairline
contacts. The battery/shell line is a false alarm: FreeCAD's exact check gives 0 mm3. Chips and labels on bought-in boards are representative.
Measure the real parts before printing anything that holds them.

## Files
`viewer/` interactive 3D page (serve it from a web server) | `figures/` renders | `cad/` FreeCAD model, STEP assembly, `parts/` STEP+STL | `electronics/` KiCad project, Gerbers, schematic, parts | `software/` link program, its test,
ArduPilot parameters | `analysis/`, `structure/` all scripts and results | `BOM.csv`

## Rebuilding
Needs FreeCAD, CalculiX, XFOIL, KiCad 10, and Python with torch, numpy, scipy, matplotlib, gmsh, bpy, pillow and manifold3d.
```bash
STAGE=mesh freecadcmd cad/build_cad.py     # also: parts, doc
python3 cad/clash.py cad/build/solids.pkl
python3 cad/render.py cad/build/asm.pkl hero 30 0.9
python3 software/test_fibre_bridge.py
```
Ubuntu's XFOIL crashes on harmless floating-point traps. Before `analysis/polars.py`, run
`gcc -shared -fPIC -o nofpe.so nofpe.c` in `analysis/`. For `structure/beso_run`, clone github.com/calculix/beso and set `BESO_DIR` to it.
