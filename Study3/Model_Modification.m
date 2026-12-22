
%% =========================================================================
%  Knee Flexion/Extension with Seat Contact 
%  - Seated posture using Gait2392
%  - Pelvis translations free; pelvis rotations initialized to zero
%  - 12 posterior contact spheres per thigh (proximal → distal)
%  - 8 pelvic contact spheres (wide posterior coverage including ischial area)
%  - All spheres interact with a single seat ContactHalfSpace (the seat plane)
%  - Stable Hunt–Crossley contact parameters and small preload on the seat
% =========================================================================

clear; clc;
import org.opensim.modeling.*;

%% ------------------------------
%  Load base model
% -------------------------------
model = Model('Final.osim');
model.setName('Seated');

cs = model.getCoordinateSet();

%% ------------------------------
%  Seated posture (default values)
%  Note: In Gait2392, knee flexion is NEGATIVE for flexed postures
% -------------------------------
% Pelvis rotations at zero (you can lock them in the optional section below)
cs.get('pelvis_tilt').setDefaultValue(deg2rad(-6.75169599));
cs.get('pelvis_list').setDefaultValue(deg2rad(2.88770955));
cs.get('pelvis_rotation').setDefaultValue(deg2rad(175.44511837));

% Hips ~90° flexion
cs.get('hip_flexion_r').setDefaultValue(deg2rad(61.19064132));
cs.get('hip_flexion_l').setDefaultValue(deg2rad(62.84546785));

% Knees ~90° flexion 
%cs.get('knee_angle_r').setDefaultValue(90*pi/180);
%cs.get('knee_angle_l').setDefaultValue(90*pi/180);

% Ankles neutral
%cs.get('ankle_angle_r').setDefaultValue(0);
%cs.get('ankle_angle_l').setDefaultValue(0);

%% ------------------------------
%  Seat contact parameters
% -------------------------------
seatHeight       = 0.0;      % [m] seat plane height in Ground frame
pelvis_clearance = 0.185;   % [m] small preload (1–3 mm works well)
radius_thigh     = 0.030;    % [m] thigh sphere radius (smaller = smoother)
radius_pelvis    = 0.030;    % [m] pelvic sphere radius

% Pelvis initial placement (over the seat with slight preload)
cs.get('pelvis_ty').setDefaultValue(seatHeight + pelvis_clearance);
cs.get('pelvis_tx').setDefaultValue(0);
cs.get('pelvis_tz').setDefaultValue(0);

%% ------------------------------
%  Seat HalfSpace (on Ground)
%  ContactHalfSpace default normal is +X.
%  Rotate -90° about Z so the normal points to -Y (downwards),
%  which makes the seat push upwards (+Y) when penetrated from above.
% -------------------------------
seatOri   = Vec3(0, 0, -deg2rad(70));
seatPlane = ContactHalfSpace(Vec3(0, seatHeight, 0), seatOri, model.getGround());
seatPlane.setName('seat_plane');
seatPlane.connectSocket_frame(model.getGround());
model.addComponent(seatPlane);

%% ------------------------------
%  Contact spheres: thighs & pelvis
% -------------------------------
femur_r = model.getBodySet().get('femur_r');
femur_l = model.getBodySet().get('femur_l');
pelvis  = model.getBodySet().get('pelvis');

% Local frames:
% - Femur:  X (anterior + / posterior -), Y (proximal + / distal -), Z (lateral + / medial -)
% - Pelvis: X (anterior + / posterior -), Y (superior + / inferior -), Z (lateral + / medial -)

% THIGHS: posterior line of support, dense coverage from proximal to distal
% (12 spheres per thigh; adjust density as needed)
locs_r = [ ...
   -0.035, -0.08,  0.035;   -0.035, -0.08, -0.035;    % proximal-most
   
   %-0.035, -0.16,  0.035;   -0.035, -0.16, -0.035;
   -0.035, -0.20,  0.035;   -0.035, -0.20, -0.035;
   %-0.035, -0.24,  0.035;   -0.035, -0.24, -0.035;
 
   -0.035, -0.32,  0.035;   -0.035, -0.32, -0.035];    % distal-most

% Mirror the right thigh layout for the left thigh
locs_l = locs_r;

% PELVIS: wide posterior coverage including ischial area
% 8 spheres: extra posterior row + posterior + mid rows (lateral/medial pairs)
% Tune Y (more negative = lower) to align with the seat plane as needed.
pelvis_locs = [
   %-0.060, -0.085,  0.060;  -0.060, -0.085, -0.060;  
   %-0.060, -0.095,  0.030;  -0.060, -0.095, -0.030;  
   -0.060, -0.100,  0.060;  -0.060, -0.100, -0.060;  
];

%% ------------------------------
%  Hunt–Crossley contact parameters
%  Start soft for stability; increase stiffness only if you need less indentation.
% -------------------------------
stiffness    = 1e6;   % [N/m] try 1e6–1e7 depending on seat padding "feel"
dissipation  = 0.5;   % [s/m]
mu_static    = 0.6;
mu_dynamic   = 0.45;  % must be <= mu_static
mu_viscous   = 0.01;
v_transition = 0.1;   % [m/s]

%% ------------------------------
%  Create thigh contact spheres (right & left)
% -------------------------------
for k = 1:size(locs_r,1)
    % Right
    nameSphR = sprintf('thigh_r_sph%02d', k);
    sphR = ContactSphere( ...
        radius_thigh, ...
        Vec3(locs_r(k,1), locs_r(k,2), locs_r(k,3)), ...
        femur_r);
    sphR.setName(nameSphR);
    sphR.connectSocket_frame(femur_r);
    model.addComponent(sphR);

    % Left
    nameSphL = sprintf('thigh_l_sph%02d', k);
    sphL = ContactSphere( ...
        radius_thigh, ...
        Vec3(locs_l(k,1), locs_l(k,2), locs_l(k,3)), ...
        femur_l);
    sphL.setName(nameSphL);
    sphL.connectSocket_frame(femur_l);
    model.addComponent(sphL);
end

%% ------------------------------
%  Create pelvic contact spheres
% -------------------------------
for p = 1:size(pelvis_locs,1)
    nameSphP = sprintf('pelvis_sph%02d', p);
    sphP = ContactSphere( ...
        radius_pelvis, ...
        Vec3(pelvis_locs(p,1), pelvis_locs(p,2), pelvis_locs(p,3)), ...
        pelvis);
    sphP.setName(nameSphP);
    sphP.connectSocket_frame(pelvis);
    model.addComponent(sphP);
end

%% ------------------------------
%  Add Hunt–Crossley forces for all spheres vs the same seat HalfSpace
% -------------------------------
% Thighs
for k = 1:size(locs_r,1)
    % Right
    hcR = HuntCrossleyForce();
    hcR.setName(sprintf('hc_seat_thigh_r%02d', k));
    hcR.addGeometry(sprintf('thigh_r_sph%02d', k));
    hcR.addGeometry('seat_plane');
    hcR.setStiffness(stiffness);
    hcR.setDissipation(dissipation);
    hcR.setStaticFriction(mu_static);
    hcR.setDynamicFriction(mu_dynamic);
    hcR.setViscousFriction(mu_viscous);
    hcR.setTransitionVelocity(v_transition);
    model.addForce(hcR);

    % Left
    hcL = HuntCrossleyForce();
    hcL.setName(sprintf('hc_seat_thigh_l%02d', k));
    hcL.addGeometry(sprintf('thigh_l_sph%02d', k));
    hcL.addGeometry('seat_plane');
    hcL.setStiffness(stiffness);
    hcL.setDissipation(dissipation);
    hcL.setStaticFriction(mu_static);
    hcL.setDynamicFriction(mu_dynamic);
    hcL.setViscousFriction(mu_viscous);
    hcL.setTransitionVelocity(v_transition);
    model.addForce(hcL);
end

% Pelvis
for p = 1:size(pelvis_locs,1)
    hcP = HuntCrossleyForce();
    hcP.setName(sprintf('hc_seat_pelvis_%02d', p));
    hcP.addGeometry(sprintf('pelvis_sph%02d', p));
    hcP.addGeometry('seat_plane');
    hcP.setStiffness(stiffness);
    hcP.setDissipation(dissipation);
    hcP.setStaticFriction(mu_static);
    hcP.setDynamicFriction(mu_dynamic);
    hcP.setViscousFriction(mu_viscous);
    hcP.setTransitionVelocity(v_transition);
    model.addForce(hcP);
end

%% ------------------------------
%  (Optional) Add a cuff weight to the shank for loading experiments
%  Keep inertia consistent with visuals; comment out if not needed.
% -------------------------------
mass_shank = 3.0;    % [kg]
r_weight   = 0.02;   % [m]
L_weight   = 0.12;   % [m] total length ~12 cm (cuff-like)

I_long  = 0.5  * mass_shank * r_weight^2;
I_trans = (1/12)* mass_shank * (3*r_weight^2 + L_weight^2);

shankWeight = Body('shank_weight', mass_shank, Vec3(0,0,0), ...
                   Inertia(I_trans, I_trans, I_long, 0,0,0));
model.addBody(shankWeight);

tibia_r = model.getBodySet().get('tibia_r');
parentLocation    = Vec3(0.03, -0.30, 0.00);  % ~30 cm distal from knee, small lateral offset
parentOrientation = Vec3(0.0,  0.0,  0.0);
childLocation     = Vec3(0.0,  0.0,  0.0);
childOrientation  = Vec3(0.0,  0.0,  0.0);

weldWeight = WeldJoint('weld_shank_weight', ...
    tibia_r, parentLocation, parentOrientation, ...
    shankWeight, childLocation, childOrientation);
model.addJoint(weldWeight);

vizWeight = Cylinder(r_weight, L_weight/2);  % visual height is half-length
vizWeight.setName('shank_weight');
appW = Appearance();
appW.set_color(Vec3(0.2, 0.6, 0.8));  % teal
appW.set_opacity(0.9);
vizWeight.set_Appearance(appW);
shankWeight.attachGeometry(vizWeight);

%% ------------------------------
%  Finalize, initialize, and save the model
% -------------------------------
model.finalizeConnections();
state = model.initSystem();
model.print('Individual_Seated.osim');