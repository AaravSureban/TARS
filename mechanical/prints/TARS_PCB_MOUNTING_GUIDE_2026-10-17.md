# Revision 3 mounting guide - updated October 17, 2026

This replaces the earlier mounting proposal. Uses the user's latest narrowed 73.66 x 142.24 x 1.60 mm PCB, without changing that outline. Original robot STEP is unchanged; the DXF is a mounting-reference sketch, not a modified solid front plate.

## Mounting pose

Use robot CAD coordinates in millimeters. Component side faces inward. PCB world X=-51.66..22.00, Z=13.75..155.99. Its bottom is 13.5 mm above the plate bottom (Z=0.25), and its top is 1.51 mm below the existing cutout at Z=157.5.

Use 6 mm spacers from the inner plate to the PCB back: plate Y=-41.50, PCB back Y=-35.50, component-side PCB surface Y=-33.90. Do not substitute taller spacers without rechecking motion clearance. Check actual lead lengths, solder, hardware and printed support strength before assembly. Avoid ferromagnetic mounting hardware near the magnetometer.

For a KiCad export using absolute PCB X and STEP Y=-PCB Y:
- robot X = 108.36 - STEP X
- robot Y = -33.90 + STEP Z
- robot Z = 181.39 + STEP Y

An auxiliary/grid-origin export needs its origin offset applied first. These formulas do not change the original robot file.

## Mounting centers

Nominal 3.2 mm PCB mounting holes map to:
- H1: robot X=16.92, Z=150.91
- H2: robot X=-41.50, Z=151.87
- H3: robot X=-36.42, Z=18.83
- H4: robot X=16.92, Z=28.99

H2 moved from PCB (157.48,29.52) to (149.86,29.52); the 7 mm copper-clearance rule area moved with it. Its center is now 10.16 mm from the right edge, leaving the full 7 mm seating region on the PCB. The deeper inset also avoids drilling through the plate's outside decorative groove near robot X=-45. Other PCB mounting holes were not moved.

Use matching supports/bosses or suitable clearance holes in the plate. These do not replace existing cover fasteners. DXF PCB_MOUNT_3P2 circles identify the new mounting locations; plate, cutout and existing-hole layers are references, not new cuts. The drawing uses robot X/Z coordinates, not a mirrored outside-view drilling template.

## Servo plug and cable space

J3/J4 remain the same right-angle Molex 0022057035 headers, in the user's existing positions. No electrical pinouts, footprints/pads or port orientations changed. Both still face the board bottom.

Raising the board's mounting pose by 3.5 mm gives 11.25 mm from connector mouth height Z=13.75 to the tray inner floor Z=2.50. Reserve the first 10 mm below each mouth for the mated plug rear and cable bend: Z=3.75..13.75, giving 1.25 mm nominal floor clearance for that envelope. The DXF SERVO_PLUG_WIRE_RESERVE layer includes a 1 mm lateral margin around each 9.9 mm-wide header:
- J3 reserve X=3.35..15.25.
- J4 reserve X=-15.65..-3.75.

The proposed depth corridor is Y=-33.9..-21.9, toward the robot interior. Keep these corridors free of battery, cradle, fasteners and loose harness loops. Plug cables in with the front plate removed before final assembly; the sketch does not prove finger/tool access with the robot closed.

IMPORTANT: The 10 mm plug/bend allowance is a design reservation, NOT a measurement or exact mated CAD model of the user's cable. Check the actual cable fits within it without kinking, side-loading, or pulling the connector. If it needs more than 10 mm, stop and adjust the mechanical arrangement before fabrication. Do not infer a universal wire bend radius from this envelope.

## J9 and other clearance checks

J9 moved another 3.5 mm toward the PCB bottom, from (91.660,87.655) to (91.660,91.155), compensating for the raised mounting pose. Its part, angle and electrical connections are unchanged. It still spans robot Z=77.535..93.344, leaving 3.906 mm below the moving assembly's lowest modeled vertex at Z=97.25. The assumed +50 mm upward stroke increases this separation.

The J9 body remains at X=10.782..21.983, clearing the fixed actuator envelope by 3.38 mm in X. Screw-terminal pin rear clearance remains about 2.60 mm with 6 mm spacers. J2 pin tips now have about 16.02 mm to the inner sidewall. These are targeted mesh/envelope checks, not a complete solid/joint-motion simulation.

Route limit-switch wires below and away from the moving crossbar. Disconnect SWD jumper leads before motion unless their plugged-in height has been checked. USB/cable installation and the inward-facing ToF's intended optical sightline remain separate checks.

## Servo 3D model correction

The old illustrative model used Cylinder primitives. KiCad's importer discards those nodes, so the housing appeared without contacts. It was replaced by a flat IndexedFaceSet mesh with three individual metal contacts. A native isolated-board VRML test showed zero contact materials before and three after. The header's 2.50 mm pitch and 0.70 mm contacts / 3.50 mm exposed mating length were checked against the manufacturer drawing. Plastic internals and hidden bends remain illustrative; the model is explicitly NOT manufacturer CAD.

The old envelope is recoverable from the backup. Both board instances and the local footprint library now reference the new model filename, avoiding an old cached model path.

Drawings reviewed using the PDF skill:
- Header drawing SD-5268-NA, mirror: https://biakom.com/pdf/022057035_Molex.pdf
- Housing drawing 52640001-SD, pages 4-5 of the distributor packet: https://images.100y.com.tw/pdf_file/10-molex-5037-5083.pdf
- Primary connector page: https://www.molex.com/en-us/products/part-detail/0022057035
- KiCad importer source confirming discarded Cylinder primitives: https://docs.kicad.org/doxygen/vrml2__base_8cpp_source.html

## Scope, verification and recovery

Changed only H2 plus its rule area, J9 placement, the mounting comment, and J3/J4's 3D references/model. The schematic, connector pin assignments, other component placements, current outline and routing are unchanged. Updated this guide and DXF outside the live project.

DRC still has the same five existing errors and one warning; 352 unrouted items remain, no schematic-parity discrepancies. This update does not approve fabrication, current/thermal behavior, ToF sightline or exact cable fit.

Recovery project: reference archive port_clearance_before_2026-10-17/tars. Exact pre-change saved-project ZIP: port_clearance_saved_project_before_2026-10-17.zip. The separately named port_clearance_zip_before file preserves the older packaged ZIP and may predate the user's latest board edits. Checks, drawings and previews remain in workspace work/.
