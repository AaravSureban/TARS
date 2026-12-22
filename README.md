# TARS – ECE 395 walking robot

STM32G071 custom PCB driving a linear actuator (DRV8876) and two FEETECH STS3215 servos,
with a VL53L1X ToF sensor that stops the robot at 120 mm.

Built by Aarav Sureban and Nikhil Kanchi.

<img src="docs/report/photos/robot_front.jpg" alt="TARS robot" width="350">

- [Final report](docs/report/TARS_ECE395_Final_Report.pdf)
- [Schematic](hardware/tars_schematic.pdf)
- [Firmware](firmware/tars/Core/Src/main.c)
- [Full robot CAD](mechanical/cad/tars.step)

## Folder layout

| Folder | What is in it |
|---|---|
| `firmware/tars/` | STM32CubeIDE project. `Core/Src/main.c` is the live firmware. Import it with File > Import > Existing Projects into Workspace. |
| `hardware/kicad/` | Current Revision 3 KiCad project (schematic, PCB, custom symbols, footprints, 3D models). |
| `hardware/fabrication/` | Gerbers (`tars_fab.zip`), stencil (`tars_stencil.zip`), interactive BOM (`ibom.html`), Gerber previews. |
| `hardware/bom/` | Parts list. |
| `hardware/checks/` | DRC and ERC reports. |
| `hardware/testpoint_map.csv` | What every test point on the board is connected to. |
| `mechanical/cad/` | Full robot STEP (`tars.step`), retracted pose, front plate, crossbar, PCB STEP. |
| `mechanical/prints/` | Printable right arm, servo cap and shims (STL/3MF), PCB mounting DXF and guide. |
| `docs/report/` | Final report PDF, with its LaTeX source, figures and photos. |

## Known as-built differences from the schematic

- The motor driver fitted is a DRV8876 (the schematic says DRV8874), with R22 about 825 ohm.
- C56 (100 pF) is not populated.
- F2 is fitted with a 3 A fuse (the design uses 10 A), and J7 has a wire jumper instead of a switch.
- The magnetometer (U8) and limit switch circuit (U21, U22, J9) are not populated. The USB-C connector (J6) broke off in the last week.
- TP21 (nSLEEP) read 0.7 V and TP22 (VREF) read 2 V during bring-up. The cause was never found.
