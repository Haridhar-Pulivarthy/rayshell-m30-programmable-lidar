# M30 Mount Assembly Guide

Step-by-step assembly of our 3D-printed M30 mount on a TurtleBot 4. Written by Lijing Mei.

Not covered here: CAD files, print settings, the power bank that powers the M30, and the support wheel we added to
stop the robot from wobbling. The printed mount stays with the team. For power, network and software setup, see
`SETUP.md`.

## Before you begin

This guide describes how to assemble the M30 custom mount and install its sensor and electronics on TurtleBot 4. Begin with all 3D-printed parts ready for assembly.

## Required components
- Two stepped support frames, white lower tray, and black upper platform
- PCB/fan carrier, printed circuit board (PCB) with heat sink, and cooling fan
- Slotted sensor base, metal mounting plate, M30 sensor, and ribbon cable
- Matching screws and nuts

## Required tools

Phillips screwdriver, matching hex key, and nut driver. Use an electrostatic discharge (ESD)-safe work surface when handling electronics.

## Hardware verification

Install the support frames on TurtleBot 4 before attaching the platforms. Verify screw dimensions, thread engagement, connector orientation, supply voltage, and fastening details against the actual hardware. CAD files and printing settings are not included.

## Assembly sequence

Support frames → Lower tray → Upper platform → PCB and cooling fan → M30 sensor holder → Final integration

## Step 01 - Secure the support frames to TurtleBot 4
- Switch off TurtleBot 4 and disconnect external power. Position both support frames on the robot deck with their shorter ledges facing the same side.
- Align the four mounting feet with the existing mounting points on the robot deck.
- Install the matching screws and confirm that both frames are secure before attaching either platform.

| <img src="mount_guide/image1.jpg" width="260"> | <img src="mount_guide/image2.jpg" width="260"> |
|:---:|:---:|
| Robot deck and detached support frame | Support frame secured to the robot deck |

## Step 02 - Position the lower tray
- Place the white lower tray across the shorter ledges of the installed support frames. Align the tray holes with the frame attachment points.
- Loosely insert the matching socket-head screws to allow final alignment.

| <img src="mount_guide/image3.jpg" width="260"> | <img src="mount_guide/image4.jpg" width="260"> | <img src="mount_guide/image5.jpg" width="260"> |
|:---:|:---:|:---:|
| Support frames, tray, and hardware | Tray spanning both frames — bench reference | Lower tray positioned on the robot |

## Step 03 - Secure the lower tray
- Check that the captive fasteners in the frame slots align with the tray mounting holes.
- Install two screws at each end of the tray and tighten evenly with the matching hex key. Avoid deforming the printed plastic.

| <img src="mount_guide/image6.jpg" width="300"> |
|:---:|
| Lower tray fastener detail |

## Step 04 - Install the upper platform
- Place the black upper platform across the taller ledges of the installed support frames. Align the four outer holes and tighten the matching screws evenly.
- Keep the inner mounting holes available for the M30 sensor holder. Check that both platforms are stable and that the LiDAR is unobstructed.

| <img src="mount_guide/image7.jpg" width="260"> | <img src="mount_guide/image8.jpg" width="260"> | <img src="mount_guide/image9.jpg" width="260"> |
|:---:|:---:|:---:|
| Upper platform and frame — bench reference | Completed platform structure — bench reference | Both platforms installed on TurtleBot 4 |

## Step 05 - Install the PCB in its carrier
- With power disconnected, position the PCB on the round standoffs in the white carrier, with the heat sink facing the fan opening.
- Align the board mounting holes and gently tighten the four matching screws. Leave the four square carrier posts available for mounting.

| <img src="mount_guide/image10.jpg" width="260"> | <img src="mount_guide/image11.jpg" width="260"> |
|:---:|:---:|
| PCB positioned on its carrier | PCB mounting holes and screws |

## Step 06 - Install the cooling fan and power lead
- Position the fan over the circular opening in the carrier, observing the intended airflow direction.
- Align the four corner holes and install the four matching long screws. Ensure that the screw tips cannot contact the PCB.
- Route the wires away from the fan blades. Verify the voltage and pinout before connecting the keyed power lead.

| <img src="mount_guide/image12.jpg" width="260"> | <img src="mount_guide/image13.jpg" width="260"> |
|:---:|:---:|
| Cooling fan and mounting screws | Secured fan with power lead connected |

## Step 07 - Assemble the M30 sensor holder
- Insert the lower edge of the metal mounting plate into the slot in the white printed base.
- Align the two plate attachment holes with the central base holes. Insert the two matching screws from underneath and tighten gently.
- Leave the four outer holes available for mounting the holder to the upper platform.

| <img src="mount_guide/image14.jpg" width="260"> | <img src="mount_guide/image15.jpg" width="260"> | <img src="mount_guide/image16.jpg" width="260"> |
|:---:|:---:|:---:|
| Metal plate, slotted base, and two screws | Plate seated in the base before tightening | Two screws installed on the underside |

## Step 08 - Attach the M30 sensor to the metal plate
- Feed the ribbon cable through the plate slot without twisting or creasing it. Align the sensor mounting tabs with the four plate holes.
- Insert four matching screws and secure them with four nuts on the rear of the plate. Tighten evenly while supporting the sensor. Avoid touching the optical windows.

| <img src="mount_guide/image17.jpg" width="260"> | <img src="mount_guide/image18.jpg" width="260"> | <img src="mount_guide/image19.jpg" width="260"> |
|:---:|:---:|:---:|
| M30 sensor and mounting components | Sensor and four screw-and-nut pairs | Screw ends before nuts are installed |

| <img src="mount_guide/image20.jpg" width="260"> | <img src="mount_guide/image21.jpg" width="260"> |
|:---:|:---:|
| Four nuts installed on the rear plate | Completed M30 sensor holder, front view |

## Step 09 - Connect and install the subassemblies
- With power off, connect the ribbon cable to the matching PCB connector, checking contact orientation and latch engagement.
- Position the PCB/fan carrier on the white lower tray and the M30 sensor holder on the black upper platform. Align the holes and secure both assemblies with the verified hardware.
- Leave a gentle loop in the ribbon cable and route all wires clear of the fan and LiDAR.

| <img src="mount_guide/image22.jpg" width="260"> | <img src="mount_guide/image23.jpg" width="260"> | <img src="mount_guide/image24.jpg" width="260"> |
|:---:|:---:|:---:|
| PCB and cable clearance | Side view of the PCB carrier | Sensor and electronics subassemblies |

| <img src="mount_guide/image25.jpg" width="260"> | <img src="mount_guide/image26.jpg" width="260"> |
|:---:|:---:|
| Ribbon cable routing between assemblies | Fully assembled M30 Custom Mount |

**Final check:** Confirm both assemblies are secure, the ribbon cable is free of strain, and the fan and LiDAR are unobstructed.
