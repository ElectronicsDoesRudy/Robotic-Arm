# Robotic Arm

this is my capstone robotic arm, the **no wrist itteration**, and it follows straight on from the earlier build plan where i dropped the wrist joint cuz making it was getting way too hard for the time and tools i have. the arm has 4 motors in total, a rotating base, a shoulder, an elbow and a geared two finger gripper, and the whole idea is that my laptop watches my hand through the desktop camera w/ a python CV script and sends servo angles over USB to an ESP32 that sits inside the base, so the arm copies what my hand does, like a **digital twin** of my hand. that mirroring is the main goal of the project, lifting heavy things is not (the 500ml bottle in the write up is only a hypothetical load used to size the servos).

the arm itself is **3D printed in PETG as clamshell halves** that bolt together around the servos, so the motors and almost all the wiring end up **hidden inside the shell**, and the base is a **laser cut 4mm MDF box** w/ a printed electronics tray (the MBO, aka the motherboard) and a printed base servo mount that both just drop into holes in the top plate. everything was modelled in code (CadQuery, which makes STEP and STL files) so every dimension in the write up is the same number the model uses, and if a real part measures differently the model can be regenerated instead of being redrawn.

the issues on this repo go through the approach, the parts and tools, the 3D model, how to print and laser cut it, the full wiring w/ wire lengths and rotating clearances, the datasheets and the engineering checks. all the ideas, engineering decisions, sketches and original designs are mine, and Claude (Anthropic) was used to improve, execute and document the parts where my own knowledge wasnt enough yet, mainly the 3D model, the DXF, the checks and the wording, which is also said in the commits it helped prepare.

the render below is the full model in its home pose, which is upper arm straight up and forearm level, w/ the base servo, shoulder and elbow all at 90° on the servo scale.

<img src="docs/images/v2_01_full_home.png" alt="V2 full assembly in the home pose: MDF box w/ electronics tray at the back left, skirt and turntable, flared tower, upper arm, straight forearm and serrated claws" width="800">

### **Versions**

| Version | Date | What changed | Files |
| --- | --- | --- | --- |
| V1 | 21 Dec 2026 | first full model: clamshell arm, MDF base, MBO tray, MG996R gripper on top of the forearm | commit 1885121 (all V1 STL, STEP, DXF, 3MF) |
| V2 (current) | 26 Dec 2026 | from the design 2 sketches: MG90S + rack and pinion gripper w/ serrated claws, straight slim forearm, symmetric tower w/ the wires inside, chamfered foot w/ 4 corner bolts, wires hidden through the turntable, skirt, 150mm turntable where every hole has a job | this commit onward, the folders always hold the latest version |

the issues have a section per version, V1 first and then each improvement, w/ labelled pictures.

<img src="docs/images/v1_vs_v2_full.png" alt="V1 next to V2" width="800">
