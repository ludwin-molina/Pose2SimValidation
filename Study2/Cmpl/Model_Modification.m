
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
model = Model('ScaledModel.osim');
model.setName('Seated');

cs = model.getCoordinateSet();

%% ------------------------------
%  Load movement file (.mot)
% ------------------------------
statesReferenceMot = 'Test1_kinematics.mot';
table = TimeSeriesTable(statesReferenceMot);

% Obtener tiempo inicial
time = table.getIndependentColumn();
initialTime = time.get(0);

% Obtener etiquetas de columnas
labels = table.getColumnLabels();

% Obtener la primera fila
row = table.getRowAtIndex(0);

%% ------------------------------
%  Assign initial coordinate values
% ------------------------------
for i = 0 : labels.size()-1
    
    coordName = char(labels.get(i));
    
    % Verificar que esa coordenada exista en el modelo
    if cs.contains(coordName)
        
        value = row.get(i);
        
        % Si tu .mot está en grados:
        valueRad = deg2rad(value);
        
        cs.get(coordName).setDefaultValue(valueRad);
        
    end
end

disp('Initial posture loaded from .mot successfully.')

%% ------------------------------
%  Seat contact parameters
% -------------------------------
seatHeight       = -0.25+0.021;      % [m] seat plane height in Ground frame
radius_thigh     = 0.030;    % [m] thigh sphere radius (smaller = smoother)
radius_pelvis    = 0.030;    % [m] pelvic sphere radius

% Pelvis initial placement (over the seat with slight preload)
cs.get('pelvis_ty').setDefaultValue(0);
cs.get('pelvis_tx').setDefaultValue(0);
cs.get('pelvis_tz').setDefaultValue(0);

%% ------------------------------
%  Seat HalfSpace (on Ground)
%  ContactHalfSpace default normal is +X.
%  Rotate -90° about Z so the normal points to -Y (downwards),
%  which makes the seat push upwards (+Y) when penetrated from above.
% -------------------------------
seatOri   = Vec3(0, 0, -deg2rad(90));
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

% THIGHS — posterior support line
% ==============================
% Spheres distributed along the posterior femur
% Coverage from proximal to distal regions

locs_r = [ ...
   -0.075,  -0.12,   0.040;    -0.075,  -0.12,  -0.040;    
   -0.028,  -0.24,   0.040;    -0.028,  -0.24,  -0.040;
    0.015,  -0.36,   0.040;     0.015,  -0.36,  -0.040;
   ];

% Mirror configuration for left thigh
locs_l = locs_r;

% PELVIS — posterior seat interface
% ==============================
% Multi-row posterior distribution to cover ischial region
% Lateral/medial symmetric pairs

pelvis_locs = [ -0.25, -0.02,  0.070;  -0.25, -0.02, -0.070;
                 -0.2,  -0.1,  0.070;   -0.2,  -0.1, -0.070;];

%% ------------------------------
%  Hunt–Crossley contact parameters
%  Start soft for stability; increase stiffness only if you need less indentation.
% -------------------------------
stiffness    = 2e5;   % [N/m] try 1e6–1e7 depending on seat padding "feel"
dissipation  = 0.75;   % [s/m]
mu_static    = 0.3;
mu_dynamic   = 0.1;  % must be <= mu_static
mu_viscous   = 0;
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
%  Lock all coordinates except pelvis translations (tx, ty, tz)
% -------------------------------

for i = 0 : cs.getSize()-1
    
    coord = cs.get(i);
    coordName = char(coord.getName());
    
    % Keep pelvis translations free
    if ~strcmp(coordName,'pelvis_tx') && ...
       ~strcmp(coordName,'pelvis_ty') && ...
       ~strcmp(coordName,'pelvis_tz')
        
        coord.setDefaultLocked(true);
        
    end
end

disp('All coordinates locked except pelvis_tx, pelvis_ty, pelvis_tz.')


%% ------------------------------
%  Finalize, initialize, and save the model
% -------------------------------
model.finalizeConnections();
state = model.initSystem();
model.print('Individual_Seated.osim');