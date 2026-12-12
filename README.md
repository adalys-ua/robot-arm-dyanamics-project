# robot-arm-dyanamics-project
Rigid-body dynamics project: kinematic analysis and simulation of a robotic arm modeled in SolidWorks.

Arm animation

1. System and Why I Chose It

I chose this robotic arm because it was one of the first assemblies I modeled in my engineering design course. Back then I only focused on getting the parts to fit together in SolidWorks. For this project I wanted to go back to it and look at it from a dynamics point of view: what happens when the joints actually move? A robotic arm is a good rigid-body example because it is a chain of links connected by pin joints, so each link's motion builds on the one before it. That makes it a great way to see relative-motion equations in action, since the tip's velocity and acceleration depend on every joint upstream of it. Arms like this are also used in real settings like labs, factories, and surgery, so the math connects to something that exists outside of class.

The model is a four-joint desktop robotic arm (base turntable, shoulder, elbow, wrist/hand) built as a SolidWorks assembly.

CAD assembly

Scope: I analyzed the arm moving in a single vertical plane (shoulder, elbow, and wrist rotating about parallel axes, base turntable locked). This keeps the equations manageable and satisfies the "motion about at least one axis" requirement.

2. Points of Interest and Frames

Frames diagram

Frame / Point	Location	Why I chose it
{0} Shoulder (origin)	Pin joint between the base and the lower arm	Fixed reference point of the planar chain; all motion is measured from here
{1} Elbow	Pin joint between the lower and upper arm	Shows how the upper link's motion compounds on top of the lower link's rotation
{2} Wrist	Pin joint at the hand	Third rotation in the chain; changes the orientation of the end effector
{3} Tip	End of the T-shaped hand	The point that does useful work (gripping or reaching), so its path, velocity, and acceleration matter most


Link lengths (measured in SolidWorks, units mm)
Link	Length
Lower arm (shoulder to elbow), 80 mm
Upper arm (elbow to wrist),	80 mm
Hand (wrist to tip), 50 mm

Mass properties of the full assembly (from SolidWorks): mass = 174.71 g, volume = 174,708 mm³. The inertia tensor about the center of mass is in cad/mass_properties.txt.

3. Dynamics

Let $\theta_1, \theta_2, \theta_3$ be the joint angles, each measured relative to the previous link. The absolute link angles and angular velocities/accelerations are:

$$\phi_1=\theta_1,\quad \phi_2=\theta_1+\theta_2,\quad \phi_3=\theta_1+\theta_2+\theta_3$$
$$\omega_i = \dot\phi_i, \qquad \alpha_i = \ddot\phi_i$$

Position (shoulder at the origin):

$$\mathbf r_{\text{elbow}} = L_1(\cos\phi_1,\ \sin\phi_1)$$
$$\mathbf r_{\text{wrist}} = \mathbf r_{\text{elbow}} + L_2(\cos\phi_2,\ \sin\phi_2)$$
$$\mathbf r_{\text{tip}} = \mathbf r_{\text{wrist}} + L_3(\cos\phi_3,\ \sin\phi_3)$$

Velocity (relative-motion equation, applied link by link):

$$\mathbf v_B = \mathbf v_A + \boldsymbol\omega \times \mathbf r_{B/A}$$
$$\mathbf v_{\text{elbow}} = \omega_1 L_1(-\sin\phi_1,\ \cos\phi_1)$$
$$\mathbf v_{\text{wrist}} = \mathbf v_{\text{elbow}} + \omega_2 L_2(-\sin\phi_2,\ \cos\phi_2)$$
$$\mathbf v_{\text{tip}} = \mathbf v_{\text{wrist}} + \omega_3 L_3(-\sin\phi_3,\ \cos\phi_3)$$

Acceleration:

$$\mathbf a_B = \mathbf a_A + \boldsymbol\alpha \times \mathbf r_{B/A} - \omega^2\,\mathbf r_{B/A}$$

applied to each link in the same chain (tangential term $\alpha\times r$ plus centripetal term $-\omega^2 r$).

Prescribed motion: each joint follows a smooth sinusoid, $\theta_i(t)=\theta_{i,0}+A_i\sin(\Omega_i t)$, so $\dot\theta_i$ and $\ddot\theta_i$ are known exactly.

TODO (optional, for extra credit): add angular momentum or kinetic energy of one link using the link masses and moments of inertia from SolidWorks.

4. Simulation

code/arm_sim.py computes position, velocity, and acceleration of the elbow, wrist, and tip at every time step, then animates the arm in Matplotlib and saves a GIF.

Plots

Verification: the script compares the analytic tip velocity against a numerical derivative of the tip position (central difference). At $t = 1$ s they agree to about 8 significant figures, which supports the correctness of the derived equations.

TODO: Add 2-3 sentences describing what the plots show (for example, where the tip speed peaks, and why the acceleration is largest when the joints reverse direction) and how closely the motion resembles the real arm.

How to run
bash
pip install numpy matplotlib pillow
python code/arm_sim.py

This produces arm_animation.gif and plots.png. Link lengths, starting angles, swing amplitudes, and frequencies are set in the SETTINGS block at the top of the script.

5. Repository Contents
cad/     SolidWorks files, assembly.pdf, mass properties
code/    arm_sim.py
media/   arm_animation.gif, plots.png, frames.png
README.md
6. AI Tools Used

Tool: Claude (Anthropic).

What I asked	What the AI produced	What I did myself
Shared the project requirements and asked how to get started	Overview of workflow and example systems	Chose the robotic arm and the planar scope
Uploaded my SolidWorks screenshot and asked how to set up frames	Suggested frame locations and the kinematic equations	Decided which points to track and wrote the justifications
Asked how to measure link lengths in SolidWorks	Instructions for the Measure tool (center to center)	Measured the 80 / 80 / 50 mm link lengths on my model
Asked for a Python simulation using my lengths	arm_sim.py (kinematics + animation + plots)	Ran it, adjusted parameters, checked results against the class equations
Asked for a README draft	This template	Wrote the reasoning sections and edited the text

Limitations and Future Work
The analysis is planar; the base turntable rotation is not included.
Joint motions are prescribed sinusoids rather than derived from motor torques.
Possible extension: add the base rotation for full 3D motion, or compute joint torques from link masses and inertias (inverse dynamics).
